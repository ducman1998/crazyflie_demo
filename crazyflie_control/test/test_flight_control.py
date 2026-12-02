"""Check flight math and command conversion without commanding real drones.

From the crazyflie_control package directory, run:
    pytest -q test/test_flight_control.py
Source the ROS/workspace environment first so message types can be imported.
Tests feed constructed states and targets into controllers and check velocity,
yaw, thrust, unit conversions, PID history, command limits, and square/hover
references. They report assertions/pass-fail results; they do not arm or fly drones.
Use -k <test_name_fragment> to run one behavior. Gains, reference durations, and
sample positions are set within each test rather than through flight parameters.
"""

from copy import deepcopy
import math
from types import MethodType, SimpleNamespace

import numpy as np
import pytest

from crazyflie_control.lib.body_rate_control import PIDController, default_pid_parameters
from crazyflie_control.lib.cascaded_pid import CascadedPIDController
from crazyflie_control.lib.drone_interface import DroneInterface
from crazyflie_control.lib.flight_control import (
    BodyRateCommand, BodyRatePIDController, DroneState, TargetState,
    VelocityCommand, VelocityPDController, body_rates, smooth_line,
)
from crazyflie_control.lib.swarm_flight import FlightOptions, SwarmFlightBase
from crazyflie_control.swarm_takeoff_hover_land import SwarmTakeoffHoverLand
from crazyflie_control.swarm_velocity_control import SwarmVelocityControl
import crazyflie_control.lib.swarm_flight as flight_module


def state(**kwargs):
    values = dict(position=[0, 0, 1], velocity=[0, 0, 0], attitude_rpy=[0, 0, 0], received_at=1.0)
    return DroneState(**(values | kwargs))


def test_velocity_pd_uses_velocity_feedforward_and_wrapped_yaw():
    current = state(velocity=[0.1, 0.2, 0.3], attitude_rpy=[0, 0, math.radians(179)])
    target = TargetState([0.2, -0.1, 1.1], velocity=[0.4, 0.2, 0],
                         attitude_rpy=[0, 0, math.radians(-179)], angular_velocity=[0, 0, 0.1])
    command = VelocityPDController(kp=[2, 3, 4], kd=[0.5, 0.5, 0.5], yaw_kp=2).compute(
        current, target, 0.02)
    np.testing.assert_allclose(command.velocity, [0.95, -0.1, 0.25])
    assert command.yaw_rate == pytest.approx(0.1 + 2 * math.radians(2))


def test_cascaded_pid_adapter_preserves_existing_standard_body_conventions():
    current = state(attitude_rpy=np.deg2rad([5, 10, 20]), velocity=[0.1, 0.2, -0.1])
    target = TargetState([0.1, -0.1, 1.1], velocity=[0.02, 0, 0],
                         attitude_rpy=np.deg2rad([0, 0, 25]))
    expected = CascadedPIDController(default_pid_parameters(36000, 20000)).update(
        target.position, current.position, current.velocity,
        np.rad2deg(current.attitude_rpy) * [1, -1, 1], 25, 0.02)
    command = BodyRatePIDController(36000, 20000).compute(current, target, 0.02)
    np.testing.assert_allclose(np.rad2deg(command.angular_velocity), [
        expected.roll_rate_deg_s, -expected.pitch_rate_deg_s, expected.yaw_rate_deg_s])
    assert command.thrust_pwm == expected.thrust


def test_shared_pid_matches_independent_controllers_with_interleaved_drone_history():
    shared = BodyRatePIDController(36000, 20000)
    independent = {'cf2': BodyRatePIDController(36000, 20000),
                   'cf10': BodyRatePIDController(39000, 21000)}
    shared.configure_drone('cf2', 36000, 20000)
    shared.configure_drone('cf10', 39000, 21000)
    states = {'cf2': state(drone_name='cf2', position=[0, 0, 0.9]),
              'cf10': state(drone_name='cf10', position=[0, 0, 1.1])}
    targets = {'cf2': TargetState([0.03, 0, 1], attitude_rpy=[0, 0, 0.1]),
               'cf10': TargetState([-0.02, 0.01, 1], attitude_rpy=[0, 0, -0.15])}

    def compare(name, step):
        actual = shared.compute(states[name], targets[name], step)
        expected = independent[name].compute(states[name], targets[name], step)
        np.testing.assert_allclose(actual.angular_velocity, expected.angular_velocity)
        assert actual.thrust_pwm == pytest.approx(expected.thrust_pwm)

    for _ in range(25):
        # Unequal call counts and intervals must not mix integrals or derivatives.
        for name, dt in [('cf2', 0.02), ('cf10', 0.03), ('cf2', 0.01)]:
            compare(name, dt)
    assert shared.history['cf2'] is not shared.history['cf10']
    shared.reset()
    for name in states:
        independent[name].reset()
        compare(name, 0.02)
    assert shared.history['cf10'].parameters.thrust_base == 39000


def test_pid_phase_transitions_copy_each_drones_history_without_aliasing():
    shared = BodyRatePIDController(36000, 20000)
    drones = {}
    for name, altitude in [('cf2', 0.9), ('cf10', 1.1)]:
        default = BodyRatePIDController(36000, 20000)
        default.configure_drone(name, 36000, 20000)
        shared.configure_drone(name, 36000, 20000)
        current = state(drone_name=name, position=[0, 0, altitude])
        for _ in range(30):
            default.compute(current, TargetState([0, 0, 1]), 0.02)
        drones[name] = SimpleNamespace(name=name, default_controller=default, controller=shared)
    node = SimpleNamespace(drones=drones)
    SwarmFlightBase._copy_pid_history(node, to_tracking=True)
    for name, drone in drones.items():
        current = state(drone_name=name, position=[0, 0, 0.95])
        expected = drone.default_controller.compute(current, TargetState([0, 0, 1]), 0.02)
        actual = shared.compute(current, TargetState([0, 0, 1]), 0.02)
        assert actual.thrust_pwm == pytest.approx(expected.thrust_pwm)
        assert shared.history[name]._pid is not drone.default_controller.history[name]._pid
        shared.compute(current, TargetState([0, 0, 1.05]), 0.02)
    SwarmFlightBase._copy_pid_history(node, to_tracking=False)
    for name, drone in drones.items():
        current = state(drone_name=name)
        expected = shared.compute(current, TargetState([0, 0, 1]), 0.02)
        actual = drone.default_controller.compute(current, TargetState([0, 0, 1]), 0.02)
        assert actual.thrust_pwm == pytest.approx(expected.thrust_pwm)


def test_references_have_consistent_derivatives_and_resting_endpoints():
    start, end = TargetState([1, 2, 3]), TargetState([2, 4, 6])
    for t, endpoint in [(-1, start), (0, start), (2, end), (3, end)]:
        target = smooth_line(t, start, end, 2)
        np.testing.assert_allclose(target.position, endpoint.position)
        np.testing.assert_allclose(target.velocity, 0)
        np.testing.assert_allclose(target.acceleration, 0)
    t, h = 0.7, 1e-5
    before, after = smooth_line(t - h, start, end, 2), smooth_line(t + h, start, end, 2)
    target = smooth_line(t, start, end, 2)
    np.testing.assert_allclose((after.position - before.position) / (2 * h), target.velocity)
    np.testing.assert_allclose((after.velocity - before.velocity) / (2 * h), target.acceleration)


def test_state_and_target_copy_inputs_and_expose_quaternion_attitude():
    position = np.array([0.0, 0.0, 1.0])
    current = state(position=position, attitude_rpy=[0, 0, math.pi / 2])
    target = TargetState(position, attitude_rpy=current.attitude_rpy)
    position[:] = 99
    np.testing.assert_allclose(current.position, [0, 0, 1])
    np.testing.assert_allclose(target.attitude, [0, 0, math.sqrt(0.5), math.sqrt(0.5)])
    assert current.angular_velocity is None
    with pytest.raises(ValueError):
        current.position[:] = 3
    with pytest.raises(ValueError):
        TargetState([0, float('nan'), 0])


def test_body_rate_estimation_handles_yaw_wrap_and_tilt():
    np.testing.assert_allclose(body_rates(np.deg2rad([0, 0, 179]),
                                         np.deg2rad([0, 0, -179]), 0.02),
                               [0, 0, math.radians(100)])
    result = body_rates(np.deg2rad([30, 20, 10]), np.deg2rad([30, 20, 12]), 0.02)
    np.testing.assert_allclose(result, np.deg2rad([
        -100 * np.sin(np.deg2rad(20)), 50 * np.cos(np.deg2rad(20)),
        100 * np.cos(np.deg2rad(30)) * np.cos(np.deg2rad(20))]))


def test_drone_snapshot_uses_firmware_clock_and_reports_missing_rates_after_gap():
    reader = SimpleNamespace(timestamp=(1 << 24) - 10)
    sample = SimpleNamespace(position=np.zeros(3), velocity=np.zeros(3),
                             attitude_deg=np.array([0., 0., 179.]), received_at=1., frame_id='mocap')
    reader.snapshot = lambda timeout: sample
    drone = SimpleNamespace(name='cf2', reader=reader, state_timeout=0.3, _previous=None,
                            _source_timestamp=None, _state=None)
    assert DroneInterface.snapshot(drone).angular_velocity is None
    # 20 ms onboard, despite a 50 ms DDS arrival interval and a clock rollover.
    sample = SimpleNamespace(**(vars(sample) | dict(attitude_deg=np.array([0., -2., -179.]), received_at=1.05)))
    reader.timestamp = 10
    current = DroneInterface.snapshot(drone)
    assert current.drone_name == 'cf2'
    assert current.angular_velocity_source == 'attitude_difference'
    np.testing.assert_allclose(current.attitude_rpy, np.deg2rad([0, 2, -179]))
    assert current.angular_velocity[1] == pytest.approx(math.radians(100))
    assert DroneInterface.snapshot(drone) is current
    sample = SimpleNamespace(**(vars(sample) | dict(received_at=1.55)))
    reader.timestamp = 510
    assert DroneInterface.snapshot(drone).angular_velocity is None


def test_command_transport_converts_si_units_to_existing_wire_fields():
    messages = []
    drone = SimpleNamespace(rate_publisher=SimpleNamespace(publish=messages.append))
    DroneInterface.publish(drone, BodyRateCommand(np.deg2rad([10, -20, 30]), 37000))
    msg, = messages
    np.testing.assert_allclose([msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z],
                               [-20, 10, 37000, -30])


def test_base_limits_velocity_and_rejects_mismatched_or_invalid_commands():
    node = SimpleNamespace(options=FlightOptions(
        max_horizontal_speed=0.3, max_vertical_speed=0.5, max_yaw_rate=math.pi / 4),
        command_mode='velocity')
    result = SwarmFlightBase._checked_command(node, VelocityCommand([3, 4, -2], 2))
    np.testing.assert_allclose(result.velocity, [0.18, 0.24, -0.5])
    assert result.yaw_rate == math.pi / 4
    with pytest.raises(TypeError):
        SwarmFlightBase._checked_command(node, BodyRateCommand([0, 0, 0], 36000))
    with pytest.raises(ValueError):
        SwarmFlightBase._checked_command(node, VelocityCommand([0, 0, 0], float('nan')))
    node.command_mode = 'body_rate'
    for command in [BodyRateCommand([0, 4, 0], 36000), BodyRateCommand([0, 0, 0], 60001),
                    BodyRateCommand([0, 0, 0], float('nan'))]:
        with pytest.raises(ValueError):
            SwarmFlightBase._checked_command(node, command)


@pytest.mark.parametrize('failure', [
    'wrong_output', 'blocked_controller', 'bad_target',
    'wrong_filter_output', 'wrong_filter_names', 'blocked_filter',
])
def test_swarm_checks_all_commands_before_publishing_any(monkeypatch, failure):
    now, published = [1.0], []
    monkeypatch.setattr(flight_module.time, 'monotonic', lambda: now[0])
    current = state()
    targets = {name: TargetState([0, 0, 1]) for name in ('cf1', 'cf2')}
    if failure == 'bad_target':
        targets['cf2'] = TargetState([0, 0, 2])

    def compute_second(*args):
        if failure == 'wrong_output':
            return BodyRateCommand([0, 0, 0], 36000)
        if failure == 'blocked_controller':
            now[0] += 0.2
        return VelocityCommand([0, 0, 0])

    drones = {}
    for name in targets:
        controller = SimpleNamespace(required_state_fields=(), compute=(compute_second if name == 'cf2'
                                     else lambda *args: VelocityCommand([0, 0, 0])))
        drones[name] = SimpleNamespace(name=name, stopping=False, controller=controller,
                                      ground_state=state(position=[0, 0, 0.5]), publish=published.append)
    node = SimpleNamespace(
        drones=drones, options=FlightOptions(), command_mode='velocity', phase='track',
        CONTROL_TIMEOUT=0.15, _check_running=lambda: None,
        _checked_states=lambda: {name: current for name in drones})
    for name in ('_check_position', '_check_controller_state', '_checked_command', 'filter_commands'):
        setattr(node, name, MethodType(getattr(SwarmFlightBase, name), node))

    def filter_commands(states, commands):
        if failure == 'wrong_filter_output':
            commands['cf2'] = BodyRateCommand([0, 0, 0], 36000)
        elif failure == 'wrong_filter_names':
            commands.pop('cf2')  # In-place edits must also be checked before publishing.
        elif failure == 'blocked_filter':
            now[0] += 0.2
        return commands

    node.filter_commands = filter_commands
    with pytest.raises((RuntimeError, TypeError, ValueError)):
        SwarmFlightBase._send_commands(node, {name: current for name in drones}, targets, 0.02, 1.0)
    assert not published


@pytest.mark.parametrize('phase', ['takeoff', 'track', 'land'])
def test_horizontal_radius_applies_only_during_takeoff(phase):
    node = SimpleNamespace(phase=phase, options=FlightOptions(horizontal_radius=0.3))
    drone = SimpleNamespace(name='cf1', ground_state=state(position=[2, 3, 0.2]))
    position = np.array([2.4, 3, 0.7])  # Outside the radius, at a valid altitude.
    if phase == 'takeoff':
        with pytest.raises(RuntimeError, match='outside flight bounds'):
            SwarmFlightBase._check_position(node, drone, position)
    else:
        SwarmFlightBase._check_position(node, drone, position)


def test_constant_point_trajectory_holds_each_drones_takeoff_target():
    anchors = {'cf2': TargetState([-0.3, 0, 0.6]), 'cf10': TargetState([0.3, 0, 0.7])}
    node = SimpleNamespace(tracking_start=anchors)
    for t in (0., 1., 6.):
        targets = SwarmTakeoffHoverLand.trajectory(node, t, {})
        for name, anchor in anchors.items():
            np.testing.assert_allclose(targets[name].position, anchor.position)
            np.testing.assert_allclose(targets[name].velocity, 0)
            np.testing.assert_allclose(targets[name].acceleration, 0)


def test_square_visits_four_corners_and_returns_without_changing_formation():
    anchors = {'cf2': TargetState([-0.3, 0, 0.6], attitude_rpy=[0, 0, 0.2]),
               'cf10': TargetState([0.3, 0, 0.7], attitude_rpy=[0, 0, -0.3])}
    node = SimpleNamespace(tracking_start=anchors, square_size=0.2,
                           options=FlightOptions(tracking_duration=4.))
    for t, offset in enumerate(([0, 0, 0], [0.2, 0, 0], [0.2, 0.2, 0], [0, 0.2, 0], [0, 0, 0])):
        targets = SwarmVelocityControl.trajectory(node, float(t), {})
        for name, anchor in anchors.items():
            np.testing.assert_allclose(targets[name].position, anchor.position + offset)
            np.testing.assert_allclose(targets[name].attitude_rpy, anchor.attitude_rpy)
            np.testing.assert_allclose(targets[name].velocity, 0)
            np.testing.assert_allclose(targets[name].acceleration, 0)
    midpoint = SwarmVelocityControl.trajectory(node, 0.5, {})['cf2']
    np.testing.assert_allclose(midpoint.position, anchors['cf2'].position + [0.1, 0, 0])
    assert midpoint.velocity[0] > 0 and midpoint.velocity[1] == 0


def test_pid_hover_and_thrust_validation():
    pid = PIDController(37000, 21000)
    state = DroneState([0, 0, 1], [0, 0, 0], np.deg2rad([0, 0, 15]), received_at=1.0)
    target = TargetState([0, 0, 1], attitude_rpy=np.deg2rad([0, 0, 15]))
    command = pid.compute(state, target, 0.02)
    assert command.thrust_pwm == 37000
    assert (command.roll_rate_deg_s, command.pitch_rate_deg_s, command.yaw_rate_deg_s) == (0, 0, 0)
    for thrust_base, thrust_min in [(0, 0), (60000, 20000), (36000, 36000), (float('nan'), 20000)]:
        with pytest.raises(ValueError):
            PIDController(thrust_base, thrust_min)


def test_pid_state_transfer_preserves_output_without_sharing_history():
    takeoff, tracking = PIDController(36000), PIDController(36000)
    inputs = (DroneState([0, 0, 0.95], [0, 0, 0], [0, 0, 0], received_at=1.0),
              TargetState([0, 0, 1]), 0.02)
    for _ in range(150):
        takeoff.compute(*inputs)
    tracking.copy_state_from(takeoff)
    expected = takeoff.compute(*inputs)
    assert tracking.compute(*inputs) == expected
    # Advancing tracking must leave the takeoff/landing controller independent.
    baseline = deepcopy(takeoff)
    for _ in range(20):
        tracking.compute(*inputs)
    assert takeoff.compute(*inputs) == baseline.compute(*inputs)
    with pytest.raises(ValueError, match='matching gains and thrust'):
        PIDController(37000).copy_state_from(takeoff)
