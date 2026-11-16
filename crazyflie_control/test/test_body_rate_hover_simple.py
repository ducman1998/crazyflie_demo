"""Check the replaceable controller and flight lifecycle without radio hardware."""

from dataclasses import replace
from copy import deepcopy
from types import MethodType, SimpleNamespace
import time

import numpy as np
import pytest

from crazyflie_control.body_rate_control import BodyRateCommand, PIDController, Reference
from crazyflie_control.body_rate_flight import BodyRateFlight, estimate_body_rates
from crazyflie_control.body_rate_hover_simple import BodyRateHoverDemo
from crazyflie_control.body_rate_circle_demo import CircleDemo
from crazyflie_control.cascaded_pid import CascadedPIDController, legacy_fields
from crazyflie_control.supervisor import SupervisorReader
from test_ros_mission import mission  # Reuse the isolated DDS mock-server fixture.


def attitude_sample(angles, received_at):
    return SimpleNamespace(attitude_deg=np.array(angles, dtype=float), received_at=received_at)


def test_angular_velocity_wraps_yaw_and_converts_firmware_pitch():
    previous = attitude_sample([0, 0, 179], 1.0)
    current = attitude_sample([0, 0, -179], 1.02)
    np.testing.assert_allclose(estimate_body_rates(previous, current), [0, 0, 100])
    current = attitude_sample([0, 2, 179], 1.02)
    np.testing.assert_allclose(estimate_body_rates(previous, current), [0, -100, 0])


def test_angular_velocity_uses_body_axes_at_nonzero_roll_and_pitch():
    previous = attitude_sample([30, -20, 10], 1.0)
    current = attitude_sample([30, -20, 12], 1.02)
    # Pure Euler yaw motion also has body X/Y components when tilted.
    expected = [-100 * np.sin(np.deg2rad(20)),
                100 * np.sin(np.deg2rad(30)) * np.cos(np.deg2rad(20)),
                100 * np.cos(np.deg2rad(30)) * np.cos(np.deg2rad(20))]
    np.testing.assert_allclose(estimate_body_rates(previous, current), expected)


@pytest.mark.parametrize('timestamp', [0.9, 1.0, 1.21])
def test_angular_velocity_rejects_invalid_sample_intervals(timestamp):
    with pytest.raises(ValueError, match='recent, ordered'):
        estimate_body_rates(attitude_sample([0, 0, 0], 1.0),
                            attitude_sample([0, 0, 0], timestamp))


def test_pid_hover_and_thrust_validation():
    pid = PIDController(37000, 21000)
    command = pid.compute([0, 0, 1], [0, 0, 15], [0, 0, 0], [0, 0, 0],
                          Reference([0, 0, 1], yaw_deg=15), 0.02)
    assert command.thrust_pwm == 37000
    assert (command.roll_rate_deg_s, command.pitch_rate_deg_s, command.yaw_rate_deg_s) == (0, 0, 0)
    for thrust_base, thrust_min in [(0, 0), (60000, 20000), (36000, 36000), (float('nan'), 20000)]:
        with pytest.raises(ValueError):
            PIDController(thrust_base, thrust_min)


def test_pid_state_transfer_preserves_output_without_sharing_history():
    takeoff, tracking = PIDController(36000), PIDController(36000)
    inputs = ([0, 0, 0.95], [0, 0, 0], [0, 0, 0], [0, 0, 0], Reference([0, 0, 1]), 0.02)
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


@pytest.mark.parametrize('measured_height', [1.2, 1.4])
def test_default_hover_keeps_requested_altitude(measured_height):
    position = np.array([0.1, -0.2, measured_height])
    node = SimpleNamespace(ground_z=0.3, takeoff_height=1.0,
                           tracking_start_position=position, tracking_start_yaw_deg=25.0)
    reference = BodyRateFlight.trajectory(node, 0.0)
    np.testing.assert_allclose(reference.position, [0.1, -0.2, 1.3])
    assert reference.yaw_deg == 25.0
    assert position[2] == measured_height


@pytest.mark.parametrize('rate', [50, 100])
def test_takeoff_hover_handoff_does_not_drop_thrust_trim(rate):
    # A vertical point-mass model needs 41000 PWM to hover. A lower thrustBase
    # makes the PID learn a trim during takeoff, exposing a cold-controller dip.
    dt = 1 / rate
    state = SimpleNamespace(position=np.array([0.0, 0.0, 0.3]),
                            velocity=np.zeros(3), attitude_deg=np.zeros(3))
    node = SimpleNamespace(ground_z=0.3, takeoff_height=1.0, takeoff_duration=4.0,
                           land_duration=4.0, dt=dt, pid_controller=PIDController(36000),
                           tracking_controller=PIDController(36000))
    node._checked_state = lambda **kwargs: state
    for name in ('_pid_command', 'move', 'trajectory'):
        setattr(node, name, MethodType(getattr(BodyRateFlight, name), node))
    phases = []

    def execute(trajectory, duration, controller, landing=False):
        samples = []
        for tick in range(round(duration * rate)):
            reference = trajectory(tick * dt)
            command = controller(state.position.copy(), state.attitude_deg.copy(),
                                 state.velocity.copy(), np.zeros(3), reference)
            acceleration = 9.81 * (command.thrust_pwm / 41000 - 1) - 0.25 * state.velocity[2]
            state.velocity[2] += acceleration * dt
            state.position[2] = max(node.ground_z, state.position[2] + state.velocity[2] * dt)
            if state.position[2] == node.ground_z:
                state.velocity[2] = max(0, state.velocity[2])
            samples.append((command.thrust_pwm, state.position[2], reference.position[2]))
        phases.append(samples)

    node._execute = execute
    BodyRateFlight.takeoff(node)
    height_at_handoff = state.position[2]
    assert abs(height_at_handoff - 1.3) < 0.1
    BodyRateFlight.follow_trajectory(node, node.trajectory, 3.0)
    takeoff, hover = phases
    assert abs(hover[0][0] - takeoff[-1][0]) < 500
    assert min(sample[1] for sample in hover) >= height_at_handoff - 0.01
    assert all(sample[2] == pytest.approx(1.3) for sample in hover)

    # The return to the fixed landing PID must preserve the same learned trim.
    expected = deepcopy(node.tracking_controller).compute(
        state.position.copy(), state.attitude_deg.copy(), state.velocity.copy(),
        np.zeros(3), Reference(state.position.copy()), dt)
    BodyRateFlight.land(node)
    assert phases[-1][0][0] == pytest.approx(expected.thrust_pwm)


@pytest.fixture
def simple_mission(mission, request):
    _, server = mission
    node = BodyRateHoverDemo(takeoff_height=0.1, hover_duration=0.1,
                            takeoff_duration=0.3, land_duration=0.3,
                            control_rate_hz=getattr(request, 'param', 50.0))
    node.PREFLIGHT_STABLE_DURATION = 0.05
    node.PREFLIGHT_TIMEOUT = 0.5
    node.MOTOR_STOP_MIN_DURATION = 0.1
    try:
        yield node, server
    finally:
        node.destroy_node()


@pytest.mark.parametrize('simple_mission', [50.0, 100.0], indirect=True)
def test_mission_uses_move_only_for_hover_and_restores_modes(simple_mission):
    node, server = simple_mission
    server.values['posCtlPid.thrustBase'] = 37000
    server.original['posCtlPid.thrustBase'] = 37000
    inputs = []
    original_snapshot = node.reader.snapshot

    def snapshot(*args):
        return replace(original_snapshot(*args), attitude_deg=np.array([5.0, -10.0, 20.0]))

    node.reader.snapshot = snapshot

    def move(position, orientation, linear_velocity, angular_velocity, reference):
        inputs.append((position, orientation, linear_velocity, angular_velocity,
                       reference.position, reference.velocity, reference.acceleration))
        assert position[2] > 0.35  # This callback is not used during takeoff/landing.
        np.testing.assert_allclose(orientation, [5.0, 10.0, 20.0])
        np.testing.assert_allclose(angular_velocity, [0.0, 0.0, 0.0])
        np.testing.assert_allclose(reference.position[:2], node.tracking_start_position[:2])
        assert reference.position[2] == pytest.approx(node.ground_z + node.takeoff_height)
        np.testing.assert_allclose(reference.velocity, [0.0, 0.0, 0.0])
        assert reference.yaw_deg == 20.0
        return BodyRateCommand(10.0, -20.0, 30.0, 37000.0)

    node.move = move
    node.run()
    assert inputs and all(value.shape == (3,) for sample in inputs for value in sample)
    assert any((cmd.linear.x, cmd.linear.y, cmd.linear.z, cmd.angular.z)
               == (-20.0, 10.0, 37000.0, -30.0) for cmd in server.commands)
    assert server.commands[0].linear.z == server.commands[-1].linear.z == 0
    assert server.arms == [True, False]
    assert server.values == server.original
    assert not node.airborne and not server.events
    assert node.pid_controller.parameters.thrust_base == 37000


@pytest.mark.parametrize('orientation', [[10.0, 15.0, 30.0], [-5.0, -12.0, -90.0]])
def test_move_uses_reference_and_preserves_wire_commands(simple_mission, orientation):
    node, _ = simple_mission
    node.tracking_controller = PIDController(36000)
    target_position = np.array([0.1, -0.1, 0.5])
    reference = Reference(target_position, yaw_deg=20.0)
    position, velocity = np.array([0.0, 0.0, 0.3]), np.array([0.1, -0.1, 0.05])
    expected = CascadedPIDController(node.tracking_controller.parameters).update(
        target_position, position, velocity, np.array(orientation) * [1, -1, 1],
        reference.yaw_deg, node.dt)

    command = node.move(position, orientation, velocity, np.zeros(3), reference)
    assert command.pitch_rate_deg_s == -expected.pitch_rate_deg_s
    messages = []
    node.publisher = SimpleNamespace(publish=messages.append)
    node._apply_command(command)
    message = messages[0]
    np.testing.assert_allclose(
        [message.linear.x, message.linear.y, message.linear.z, message.angular.z],
        legacy_fields(expected, 'cpp'))


def test_circle_and_controller_extensions_reuse_the_flight_loop(mission):
    _, server = mission
    node = CircleDemo(takeoff_height=0.1, tracking_duration=0.1, circle_radius=0.005,
                      takeoff_duration=0.3, land_duration=0.3)
    node.PREFLIGHT_STABLE_DURATION = 0.05
    node.PREFLIGHT_TIMEOUT = 0.5
    node.MOTOR_STOP_MIN_DURATION = 0.1
    references = []

    class TrackingController:
        def compute(self, position, orientation, velocity, angular_velocity, reference, dt):
            assert position[2] > 0.35  # Tracking controller never handles takeoff/landing.
            assert 0 < dt < 0.15
            references.append(reference)
            return BodyRateCommand(10.0, -20.0, 30.0, 37000.0)

    def create_controller():
        assert not server.arms  # A learned model can load before arming.
        assert node.thrust_base == 36000
        return TrackingController()

    node.create_tracking_controller = create_controller
    try:
        node.run()
        positions = np.array([reference.position for reference in references])
        assert len(positions) >= 3
        assert np.ptp(positions[:, 0]) > 0.001
        assert any(np.linalg.norm(reference.velocity) > 0 for reference in references)
        assert server.arms == [True, False]
        assert server.values == server.original
        assert not server.events and not node.airborne
    finally:
        node.destroy_node()


def test_circle_factory_reuses_pid_for_tracking_only(mission):
    _, server = mission
    node = CircleDemo(takeoff_height=0.1, tracking_duration=0.1, circle_radius=0.005,
                      takeoff_duration=0.3, land_duration=0.3)
    node.PREFLIGHT_STABLE_DURATION = 0.05
    node.PREFLIGHT_TIMEOUT = 0.5
    node.MOTOR_STOP_MIN_DURATION = 0.1
    tracking_heights = []
    original_move = node.move

    def move(*args):
        tracking_heights.append(args[0][2])
        assert type(node.tracking_controller) is PIDController
        return original_move(*args)

    node.move = move
    try:
        node.run()
        assert tracking_heights and min(tracking_heights) > 0.35
        assert type(node.pid_controller) is PIDController
        assert node.pid_controller is not node.tracking_controller
        assert server.arms == [True, False] and server.values == server.original
        assert not node.airborne and not server.events
    finally:
        node.destroy_node()


@pytest.mark.parametrize('radius', [0.05, 0.2, 0.5, 1.0, 2.0])
def test_circle_radius_scales_reference_and_measured_flight_boundary(mission, radius):
    _, server = mission
    node = CircleDemo(circle_radius=radius, tracking_duration=20.0)
    node.ground_z = 0.3
    node.anchor = np.array([0.2, -0.1])
    # Include some takeoff drift in addition to the full circle diameter.
    node.tracking_start_position = np.array([0.3, -0.05, 1.3])
    node.tracking_start_yaw_deg = 15.0
    state = SimpleNamespace(position=node.tracking_start_position.copy(),
                            velocity=np.zeros(3), attitude_deg=np.zeros(3))
    node.reader.snapshot = lambda: state
    node.mocap.snapshot = lambda: state.position.copy()
    try:
        for t in np.linspace(0, node.tracking_duration, 101):
            reference = node.trajectory(t)
            node._checked_reference(reference)
            state.position = reference.position.copy()
            node._checked_state()
        # A larger circle must still reject a reference or drone outside its boundary.
        outside = np.array([node.anchor[0] + node.horizontal_safety_radius + 0.01,
                            node.anchor[1], 1.3])
        with pytest.raises(RuntimeError, match='horizontal safety radius'):
            node._checked_reference(Reference(outside))
        state.position = outside
        with pytest.raises(RuntimeError, match='Horizontal position left'):
            node._checked_state()
        assert not server.arms and not server.commands
    finally:
        node.destroy_node()


@pytest.mark.parametrize('radius', [0.0, -0.1, float('nan'), float('inf'), -float('inf'), 1e308])
def test_invalid_circle_radius_is_rejected(radius):
    node = SimpleNamespace(circle_radius=radius,
                           HORIZONTAL_SAFETY_MARGIN=BodyRateFlight.HORIZONTAL_SAFETY_MARGIN)
    with pytest.raises(ValueError, match='circle_radius'):
        CircleDemo._validate_circle(node)


def test_landing_holds_measured_end_position_and_yaw(simple_mission):
    node, server = simple_mission
    move, land, pid_command = node.move, node.land, node._pid_command
    landing, references = [False], []

    def tracking(*args):
        server.x, server.y, server.yaw = 0.15, -0.1, 25.0
        return move(*args)

    def start_landing():
        landing[0] = True
        land()

    def pid_step(*args):
        if landing[0]:
            references.append(args[-1])
        return pid_command(*args)

    node.move, node.land, node._pid_command = tracking, start_landing, pid_step
    node.run()
    assert references
    for reference in references:
        np.testing.assert_allclose(reference.position[:2], [0.15, -0.1])
        assert reference.yaw_deg == 25.0
    assert not server.events


def test_controller_loading_failure_never_arms(simple_mission):
    node, server = simple_mission

    def create_controller():
        raise RuntimeError('Model loading failed')

    node.create_tracking_controller = create_controller
    with pytest.raises(RuntimeError, match='Model loading failed'):
        node.run()
    assert not server.arms and not server.commands and not server.writes


def test_invalid_controller_interface_never_arms(simple_mission):
    node, server = simple_mission
    node.create_tracking_controller = lambda: object()
    with pytest.raises(TypeError, match='compute'):
        node.run()
    assert not server.arms and not server.commands and not server.writes


@pytest.mark.parametrize('position', [[1.0, 0.0, 0.4], [0.0, 0.0, 2.0]])
def test_invalid_trajectory_reference_requests_landing(simple_mission, position):
    node, server = simple_mission
    node.trajectory = lambda t: Reference(position)
    with pytest.raises(RuntimeError, match='Trajectory reference left'):
        node.run()
    assert [event[0] for event in server.events] == ['notify', 'land']
    assert server.arms == [True, False]


def test_blocking_controller_output_is_rejected_before_publishing(simple_mission):
    node, server = simple_mission

    class SlowController:
        def compute(self, *args, **kwargs):
            time.sleep(0.16)
            return BodyRateCommand(123.0, 124.0, 125.0, 12345.0)

    node.create_tracking_controller = SlowController
    with pytest.raises(RuntimeError, match='stale|stalled'):
        node.run()
    assert not any(command.linear.z == 12345.0 for command in server.commands)
    assert [event[0] for event in server.events] == ['notify', 'land']


@pytest.mark.parametrize('fault', ['backend', 'thrust', 'mocap', 'unsafe_state'])
def test_preflight_failure_never_arms_or_commands(simple_mission, fault):
    node, server = simple_mission
    if fault == 'backend':
        server.backend = 'cflib'
    elif fault == 'thrust':
        del server.values['posCtlPid.thrustBase']
    elif fault == 'mocap':
        node.destroy_subscription(node.mocap.subscription)
    else:
        original_snapshot = node.reader.snapshot

        def unsafe_snapshot(*args):
            state = original_snapshot(*args)
            state.attitude_deg[0] = 35.0
            return state

        node.reader.snapshot = unsafe_snapshot
    with pytest.raises(RuntimeError):
        node.run()
    assert not server.arms and not server.commands and not server.writes


@pytest.mark.parametrize('fault', ['interrupt', 'bad_output', 'stale_state'])
def test_control_failure_hands_off_landing(simple_mission, fault):
    node, server = simple_mission
    original_apply = node._apply_command

    def apply(command):
        original_apply(command)
        # Wait until the scripted drone is above the touchdown threshold.
        if command.thrust_pwm > 0 and server.z > 0.36:
            if fault == 'interrupt':
                node.interrupted = True
            elif fault == 'stale_state':
                server.fail_state = True

    node._apply_command = apply
    if fault == 'bad_output':
        node.move = lambda *args: BodyRateCommand(thrust_pwm=float('nan'))
    with pytest.raises((InterruptedError, RuntimeError, ValueError)):
        node.run()
    assert server.thrust_seen
    assert [event[0] for event in server.events] == ['notify', 'land']
    if fault == 'stale_state':
        assert server.arms == [True]
        assert node.airborne
        assert server.commands[-1].linear.z > 0
    else:
        assert server.arms == [True, False]
        assert server.values == server.original
        assert server.commands[-1].linear.z == 0


def test_partial_setup_failure_restores_firmware(simple_mission):
    node, server = simple_mission
    server.reject_settings = True
    with pytest.raises(RuntimeError, match='rejected'):
        node.run()
    assert not server.thrust_seen
    assert server.values == server.original


def test_landing_keeps_pid_active_until_touchdown(simple_mission):
    node, server = simple_mission
    node.land_duration = 0.03
    node.run()
    assert server.z <= node.ground_z + 0.05
    assert not server.events
    assert server.arms == [True, False]


@pytest.mark.parametrize('fault', ['locked', 'crashed', 'tumbled', 'deck', 'missing', 'not_ready'])
def test_supervisor_blocks_preflight_without_motor_commands(simple_mission, fault):
    node, server = simple_mission
    faults = {'locked': SupervisorReader.LOCKED, 'crashed': SupervisorReader.CRASHED,
              'tumbled': SupervisorReader.TUMBLED, 'deck': SupervisorReader.DECK_FAULT,
              'not_ready': 0}
    if fault == 'missing':
        server.publish_supervisor = False
    else:
        server.supervisor_override = faults[fault]
    with pytest.raises(RuntimeError):
        node.run()
    assert not server.commands and not server.arms and not server.writes


def test_arm_service_acceptance_requires_firmware_confirmation(simple_mission):
    node, server = simple_mission
    server.reject_arm = True
    node.ARM_TIMEOUT = 0.15
    with pytest.raises(RuntimeError, match='did not confirm arming'):
        node.run()
    assert not server.thrust_seen
    assert server.arms == [True, False]
    assert server.values == server.original


def test_cleanup_waits_for_firmware_flying_flag(simple_mission):
    node, server = simple_mission
    server.auto_arm = server.armed = True
    server.flying_hysteresis = 0.8
    node.run()
    assert not server.disarmed_while_flying
    assert not server.supervisor_info() & SupervisorReader.FLYING
    assert not server.locked


def test_missing_cleanup_feedback_reports_failure_after_zero_thrust(simple_mission):
    node, server = simple_mission
    node.MOTOR_STOP_TIMEOUT = 0.4
    land = node.land

    def lose_feedback_after_touchdown():
        land()
        server.publish_supervisor = False
        node.supervisor.received_at = None

    node.land = lose_feedback_after_touchdown
    with pytest.raises(RuntimeError, match='did not confirm motors stopped'):
        node.run()
    assert server.commands[-1].linear.z == 0
    assert server.arms == [True, False]
    assert server.values == server.original


def test_two_flights_with_auto_arming_do_not_lock_between_runs(simple_mission):
    node, server = simple_mission
    server.auto_arm = server.armed = True
    server.flying_hysteresis = 2.0
    node.MOTOR_STOP_MIN_DURATION = 2.2
    for _ in range(2):
        node.run()
        assert not server.disarmed_while_flying
        assert not server.supervisor_info() & SupervisorReader.FLYING
        # Observe the firmware beyond the original 2 s watchdog failure.
        node._wait(2.1)
        assert not server.locked
        server.started = None
        server.z = 0.3
        server.thrust_seen = False
        node.ground_z = None
        node.airborne = node._thrust_sent = False
    assert server.arms == [True, False, True, False]
    assert server.values == server.original


@pytest.mark.parametrize('command', [
    BodyRateCommand(roll_rate_deg_s=181), BodyRateCommand(thrust_pwm=60001),
    BodyRateCommand(pitch_rate_deg_s=float('nan')), BodyRateCommand(thrust_pwm=-1),
])
def test_bad_commands_are_rejected_before_publishing(simple_mission, command):
    node, server = simple_mission
    with pytest.raises(ValueError):
        node._apply_command(command)
    assert not server.commands and not node.airborne
