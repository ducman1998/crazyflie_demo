from types import SimpleNamespace

import numpy as np

from crazyflie_control.state_estimate import StateEstimate
from crazyflie_control.vel_cmd_demo import VelocityCommandDemo


def run_waypoint_with_velocity(measured_velocity):
    states = iter([
        StateEstimate(np.zeros(3), np.array(measured_velocity), np.zeros(3), 1.0),
        StateEstimate(np.array([0.5, 0, 0]), np.zeros(3), np.zeros(3), 1.1),
    ])
    commands = []
    demo = SimpleNamespace(
        state=lambda: next(states), check_running=lambda: None,
        velocity=lambda command: commands.append(command), sleep=lambda duration: None,
        phase_timeout=1.0, position_tolerance=0.1, max_speed=1.0, rate=20.0)
    VelocityCommandDemo.move_to_waypoint(demo, np.array([0.5, 0, 0]))
    return commands


def test_waypoint_pd_damps_using_logged_estimator_velocity():
    stationary = run_waypoint_with_velocity([0, 0, 0])
    moving_toward_goal = run_waypoint_with_velocity([1, 0, 0])
    assert 0 < moving_toward_goal[0][0] < stationary[0][0] <= 1.0
    np.testing.assert_equal(moving_toward_goal[-1], [0, 0, 0])
