"""Check obstacle avoidance outputs and pose freshness without flying drones.

From the crazyflie_control package directory, run:
    pytest -q test/test_swarm_cbf_velocity_control.py
Source the ROS/workspace environment; the optimization dependencies used by cbf
must also be installed. Tests supply positions and desired velocities, then
check separation constraints, peer/obstacle inclusion, stale-data handling,
and zero-XY fallback for infeasible constraints or solver errors. No drone
commands are sent. Test values for d_obs (meters), alpha (1/s), max_speed (m/s),
and obstacle_timeout (seconds) are set in this file. Use -k to select a test.
"""

from types import MethodType, SimpleNamespace

import cvxpy as cp
import numpy as np
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray

from crazyflie_control.lib.cbf import VelocityCBFFilter
from crazyflie_control.lib.flight_control import DroneState, VelocityCommand
from crazyflie_control.swarm_cbf_velocity_control import SwarmCBFVelocityControl
import crazyflie_control.swarm_cbf_velocity_control as cbf_module


def state(name, position):
    return DroneState(position, [0, 0, 0], [0, 0, 0], 1.0, drone_name=name)


def test_velocity_filter_reuses_qp_and_satisfies_separation_constraint():
    cbf = VelocityCBFFilter(d_obs=0.5, alpha=0.25, max_speed=0.25)
    obstacles = [[0.6, 0]]
    actual = cbf.compute([0, 0], [1, 0], obstacles)
    np.testing.assert_allclose(actual, [0.025, 0], atol=1e-6)
    assert actual[0] <= 0.025 + 1e-6
    problem = cbf.problem
    result = cbf.compute([1.2, 0], [-1, 0], obstacles)
    assert result[0] >= -0.025 - 1e-6
    assert cbf.problem is problem


def test_filter_includes_obstacles_beyond_the_old_nearest_ten_limit():
    cbf = VelocityCBFFilter(d_obs=0.5, alpha=0.25, max_speed=0.25)
    # Ten points on the left must not hide the constraining point on the right.
    obstacles = [[-0.51, 0]] * 10 + [[0.6, 0]]
    result = cbf.compute([0, 0], [0.25, 0], obstacles)
    assert cbf.obstacle_count == 11
    assert result[0] <= 0.025 + 1e-6


def test_infeasible_and_coincident_obstacles_stop_xy():
    cbf = VelocityCBFFilter(d_obs=0.5, max_speed=0.25)
    np.testing.assert_allclose(cbf.compute([0, 0], [0.2, 0], [[0.1, 0], [-0.1, 0]]), 0)
    np.testing.assert_allclose(cbf.compute([0, 0], [0.2, 0], [[0, 0]]), 0)


def test_solver_failure_never_reuses_previous_drones_solution(monkeypatch):
    cbf = VelocityCBFFilter()
    assert np.linalg.norm(cbf.compute([0, 0], [0.2, 0], [[2, 0]])) > 0

    def fail(**kwargs):
        raise cp.error.SolverError('unavailable')

    monkeypatch.setattr(cbf.problem, 'solve', fail)
    np.testing.assert_allclose(cbf.compute([0, 0], [-0.2, 0], [[2, 0]]), 0)


def filter_node(monkeypatch):
    clock = [1.0]
    monkeypatch.setattr(cbf_module.time, 'monotonic', lambda: clock[0])
    node = SimpleNamespace(
        frame_id='mocap', obstacle_names={'box1'}, obstacle_timeout=2.0,
        obstacle_positions={}, _obstacle_received_at=None,
        cbf=VelocityCBFFilter(d_obs=0.1, alpha=0.25, max_speed=0.25))
    for method in ('filter_commands', '_update_obstacles', '_obstacles_fresh'):
        setattr(node, method, MethodType(getattr(SwarmCBFVelocityControl, method), node))
    return node, clock


def poses(positions, frame='mocap'):
    message = NamedPoseArray()
    message.header.frame_id = frame
    for name, position in positions.items():
        pose = NamedPose(name=name)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, position)
        message.poses.append(pose)
    return message


def test_every_pose_message_updates_obstacles_and_keeps_complete_maps(monkeypatch):
    node, clock = filter_node(monkeypatch)
    node._update_obstacles(poses({'box1': [1, 2, 0], 'cf2': [9, 9, 0]}))
    np.testing.assert_allclose(node.obstacle_positions['box1'], [1, 2])
    assert set(node.obstacle_positions) == {'box1'}
    clock[0] = 1.01
    node._update_obstacles(poses({'box1': [3, 4, 0]}))
    np.testing.assert_allclose(node.obstacle_positions['box1'], [3, 4])
    # Even consecutive messages at the same clock time must be processed.
    node._update_obstacles(poses({'box1': [5, 6, 0]}))
    np.testing.assert_allclose(node.obstacle_positions['box1'], [5, 6])
    clock[0] = 1.02
    node._update_obstacles(poses({}))
    np.testing.assert_allclose(node.obstacle_positions['box1'], [5, 6])
    clock[0] = 1.03
    node._update_obstacles(poses({'box1': [7, 8, 0]}, frame='other_frame'))
    np.testing.assert_allclose(node.obstacle_positions['box1'], [5, 6])
    assert node._obstacle_received_at == 1.01
    clock[0] = 4.0
    assert not node._obstacles_fresh()


def test_peers_use_latest_states_exclude_self_and_preserve_vertical_velocity_and_yaw(monkeypatch):
    node, _ = filter_node(monkeypatch)
    node.obstacle_names = set()  # Peer-only avoidance needs no /poses input.
    states = {'cf2': state('cf2', [0, 0, 0.5]), 'cf10': state('cf10', [0.12, 0, 0.8])}
    commands = {'cf2': VelocityCommand([0.2, 0, 0.13], 0.4),
                'cf10': VelocityCommand([-0.2, 0, -0.15], -0.3)}
    filtered = node.filter_commands(states, commands)
    assert filtered['cf2'].velocity[0] <= 0.005 + 1e-6
    assert filtered['cf10'].velocity[0] >= -0.005 - 1e-6
    for name in states:
        assert filtered[name].velocity[2] == commands[name].velocity[2]
        assert filtered[name].yaw_rate == commands[name].yaw_rate
    states['cf10'] = state('cf10', [1, 0, 0.8])
    updated = node.filter_commands(states, commands)
    assert updated['cf2'].velocity[0] > 0.19


def test_stale_external_data_holds_xy_but_keeps_vertical_and_yaw_commands(monkeypatch):
    node, _ = filter_node(monkeypatch)
    result = node.filter_commands(
        {'cf2': state('cf2', [0, 0, 0.5])}, {'cf2': VelocityCommand([0.2, -0.1, 0.15], 0.3)})
    np.testing.assert_allclose(result['cf2'].velocity, [0, 0, 0.15])
    assert result['cf2'].yaw_rate == 0.3
