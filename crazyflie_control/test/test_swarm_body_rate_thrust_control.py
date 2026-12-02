"""Check shared square paths without starting a flight or sending drone commands.

From the crazyflie_control package directory, run:
    pytest -q test/test_swarm_body_rate_thrust_control.py
Source the ROS/workspace environment first for imported ROS dependencies.
Tests supply measured start states and verify all IDs follow the same square,
altitude/yaw remain fixed, and velocity/acceleration
match the path derivatives. Results are pass/fail assertions; no drone is armed.
trajectory_node() sets test square_size and tracking_duration;
use pytest -k <test_name_fragment> to select a particular behavior.
"""

from dataclasses import replace
from types import MethodType, SimpleNamespace

import numpy as np
import pytest

from crazyflie_control.lib.flight_control import DroneState, TargetState
from crazyflie_control.swarm_body_rate_thrust_control import SwarmBodyRateThrustControl
from crazyflie_control.lib.swarm_flight import FlightOptions


def trajectory_node():
    node = SimpleNamespace(options=FlightOptions(tracking_duration=4.0),
                           square_size=0.2, path_start={})
    for method in ('trajectory', '_square_target'):
        setattr(node, method, MethodType(getattr(SwarmBodyRateThrustControl, method), node))
    return node


def estimated_state(name):
    return DroneState([2, -1, 0.7], [0, 0, 0], [0.03, -0.02, 0.4],
                      received_at=1.0, drone_name=name)


@pytest.mark.parametrize('name', ['cf1', 'cf2', 'cf10', 'cf11'])
def test_all_ids_visit_square_corners_from_their_estimated_positions(name):
    node, current = trajectory_node(), estimated_state(name)
    for t, offset in enumerate(([0, 0, 0], [0.2, 0, 0], [0.2, 0.2, 0], [0, 0.2, 0], [0, 0, 0])):
        target = node.trajectory(float(t), {name: current})[name]
        np.testing.assert_allclose(target.position, current.position + offset)
        np.testing.assert_allclose(target.attitude_rpy, [0, 0, 0.4])
        np.testing.assert_allclose(target.velocity, 0)
        np.testing.assert_allclose(target.acceleration, 0)


def test_drones_receive_the_same_offsets_from_different_starting_positions():
    node = trajectory_node()
    states = {'cf1': estimated_state('cf1'),
              'cf2': replace(estimated_state('cf2'), position=[-1, 3, 0.9])}
    for t in np.linspace(0, 4, 17):
        targets = node.trajectory(float(t), states)
        np.testing.assert_allclose(targets['cf1'].position - states['cf1'].position,
                                   targets['cf2'].position - states['cf2'].position, atol=1e-14)
        np.testing.assert_allclose(targets['cf1'].velocity, targets['cf2'].velocity)
        np.testing.assert_allclose(targets['cf1'].acceleration, targets['cf2'].acceleration)


def test_square_velocity_and_acceleration_match_position_derivatives():
    node = trajectory_node()
    start = TargetState([0.2, -0.3, 0.7])
    t, h = 1.3, 1e-5
    before, after = node._square_target(t - h, start), node._square_target(t + h, start)
    target = node._square_target(t, start)
    np.testing.assert_allclose((after.position - before.position) / (2 * h),
                               target.velocity, atol=1e-8)
    np.testing.assert_allclose((after.velocity - before.velocity) / (2 * h),
                               target.acceleration, atol=1e-8)


def test_paths_keep_the_first_estimated_anchors_when_feedback_moves():
    node = trajectory_node()
    states = {name: estimated_state(name) for name in ('cf2', 'cf11')}
    node.trajectory(0.0, states)
    moved = {name: replace(state, position=state.position + [1, 2, 0.1],
                           attitude_rpy=[0, 0, 1.2]) for name, state in states.items()}
    targets = node.trajectory(4.0, moved)
    for name, target in targets.items():
        np.testing.assert_allclose(target.position, states[name].position)
        np.testing.assert_allclose(target.attitude_rpy, [0, 0, states[name].attitude_rpy[2]])
