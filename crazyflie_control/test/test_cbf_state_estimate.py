"""Check estimator units and mission feedback handling without drone hardware."""

from types import SimpleNamespace

import numpy as np
import pytest

from crazyflie_control import cbf


def state_message(values=None, frame='mocap'):
    return SimpleNamespace(
        values=values if values is not None else [
            -458, 982, 755, -0.2, 0.8, 90, -3, -19, -1],
        timestamp=int(cbf.time.monotonic() * 1000),
        header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=0, nanosec=0)))


def test_state_units_and_frame():
    position, yaw, frame = cbf.get_pose(state_message())
    np.testing.assert_allclose(position, [-0.458, 0.982, 0.755])
    assert yaw == pytest.approx(np.pi / 2)
    assert frame == 'mocap'


@pytest.mark.parametrize('message', [
    None, state_message([1, 2, 3]), state_message([float('nan')] * 9),
    state_message([float('inf')] * 9), state_message(frame=''),
])
def test_invalid_state_rejected(message):
    assert cbf.get_pose(message) is None


def test_stale_state_rejected():
    pose = cbf.get_pose(state_message())
    assert cbf.fresh_pose({'pose': pose, 'received_at': None}, 10) is None
    state = {'pose': pose, 'received_at': 10}
    assert cbf.fresh_pose(state, 10.5) is pose
    assert cbf.fresh_pose(state, 11.01) is None
    assert cbf.fresh_pose(state, 9) is None


@pytest.mark.parametrize('feedback', [
    'missing', 'stale', 'goal', 'partial_obstacles', 'no_obstacles', 'manual_land'])
@pytest.mark.parametrize('rate', [10.0, 20.0, 50.0])
@pytest.mark.parametrize('target', [[2.4, -2.4], [-0.5, 0.75]])
def test_mission_uses_state_estimate(monkeypatch, feedback, rate, target):
    clock = [0.0]
    callbacks, commands, services, rates = {}, [], {}, []
    altitude, velocity = [0.1], [0.0]
    landing_target = [None]
    airborne_seen = [False]
    goal_markers = []
    logger = SimpleNamespace(**{
        name: lambda *args: None for name in ['info', 'warning', 'error']})
    def velocity_command(command, yawRate):
        velocity[0] = command[2]
        commands.append(('velocity', command))

    def publisher(message):
        if isinstance(message, cbf.Marker) and message.ns == 'goal_position':
            goal_markers.append([message.pose.position.x, message.pose.position.y,
                                 message.pose.position.z])
        if isinstance(message, cbf.Twist):
            # Zero raw thrust is sent only before arming and after touchdown.
            if airborne_seen[0] and feedback != 'stale':
                assert altitude[0] <= 0.1 + cbf.TOUCHDOWN_HEIGHT
            velocity[0] = 0.0
            commands.append(('zero_thrust', altitude[0]))

    def land(targetHeight, duration):
        commands.append(('land', targetHeight, duration))
        landing_target[0] = targetHeight

    # No takeoff method: takeoff must remain velocity controlled.
    cf = SimpleNamespace(
        prefix='/cf1', cmdVelocityWorld=velocity_command,
        land=land,
        notifySetpointsStop=lambda **kw: commands.append(('notify', kw)),
        arm=lambda armed: commands.append(('arm', armed)))
    parameters = {'crazyflie_id': 'cf1', 'obstacle_names': ['box1', 'box2'],
                  'control_rate_hz': rate, 'target_position': target}
    node = SimpleNamespace(
        crazyflies=[cf], has_parameter=lambda name: True,
        get_parameter=lambda name: SimpleNamespace(value=parameters[name]),
        get_logger=lambda: logger,
        create_publisher=lambda *args: SimpleNamespace(publish=publisher),
        create_subscription=lambda typ, topic, callback, qos:
            callbacks.setdefault(topic, callback),
        create_service=lambda typ, name, callback: services.setdefault(name, callback),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: cbf.Marker().header.stamp)))
    def publish_state():
        callbacks['/cf1/state_estimate'](state_message([
            target[0] * 1000, target[1] * 1000,
            altitude[0] * 1000, 0, 0, 90, 0, 0,
            velocity[0] * 1000 if altitude[0] > 0.1 else 0.0]))

    def spin(*args, **kwargs):
        clock[0] += 0.1
        if feedback != 'missing':
            publish_state()

    def sleep(duration):
        clock[0] += duration
        if landing_target[0] is not None:
            altitude[0] = landing_target[0]
            velocity[0] = 0.0
        else:
            altitude[0] = max(0.1, altitude[0] + velocity[0] * duration)
        if altitude[0] > 0.2:
            airborne_seen[0] = True
        if feedback not in ['missing', 'stale']:
            publish_state()
        if feedback == 'manual_land' and altitude[0] > 0.4:
            services['/cbf/land'](None, SimpleNamespace())
        if feedback in ['partial_obstacles', 'no_obstacles']:
            poses = [SimpleNamespace(
                name='box2', pose=SimpleNamespace(position=SimpleNamespace(
                    x=2.0, y=3.0, z=1.0)))] if feedback == 'partial_obstacles' else []
            callbacks['/poses'](SimpleNamespace(
                poses=poses, header=SimpleNamespace(frame_id='mocap')))

    def sleep_for_rate(requested_rate):
        rates.append(requested_rate)
        sleep(1 / requested_rate)

    helper = SimpleNamespace(time=lambda: clock[0], sleep=sleep,
                             sleepForRate=sleep_for_rate)
    monkeypatch.setattr(cbf, 'Crazyswarm', lambda: SimpleNamespace(
        allcfs=node, timeHelper=helper))
    monkeypatch.setattr(cbf.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(cbf.rclpy, 'spin_once', spin)
    monkeypatch.setattr(cbf.rclpy, 'ok', lambda: clock[0] < 60.0)
    obstacle_inputs = []
    goal_inputs = []

    def controller(position, goal, obstacles):
        obstacle_inputs.append(obstacles.copy())
        goal_inputs.append(goal.copy())
        return np.zeros(2)

    monkeypatch.setattr(cbf, 'cbf_controller', controller)
    if feedback == 'missing':
        with pytest.raises(RuntimeError, match='state_estimate.*takeoff cancelled'):
            cbf.main()
        assert not commands
    elif feedback == 'stale':
        with pytest.raises(RuntimeError, match='feedback lost'):
            cbf.main()
        assert any(c[0] == 'land' for c in commands)
        assert ('arm', False) not in commands  # Touchdown feedback unavailable.
    else:
        cbf.main()
        velocities = [command[1] for command in commands if command[0] == 'velocity']
        assert any(v[2] > 0 for v in velocities)
        assert velocities[0][2] <= cbf.TAKEOFF_SPEED
        assert commands[-1] == ('arm', False)
        assert ('arm', True) in commands
        assert rates and set(rates) == {rate}
        assert airborne_seen[0]
    if feedback != 'missing':
        land_index = next(i for i, c in enumerate(commands) if c[0] == 'land')
        assert commands[land_index - 1] == ('notify', {'remainValidMillisecs': 100})
        assert commands[land_index - 2] == ('velocity', (0.0, 0.0, 0.0))
        assert commands[land_index][1] == pytest.approx(0.1 + cbf.TOUCHDOWN_HEIGHT)
    assert set(callbacks) == {'/cf1/state_estimate', '/poses'}
    if feedback == 'partial_obstacles':
        np.testing.assert_allclose(obstacle_inputs[0], [[2.0, 3.0]])
    elif feedback == 'no_obstacles':
        assert obstacle_inputs[0].shape == (0, 2)
    if feedback in ['goal', 'partial_obstacles', 'no_obstacles']:
        assert goal_markers
        np.testing.assert_allclose(goal_markers[0], [*target, cbf.TAKEOFF_ALTITUDE])
    if goal_inputs:
        np.testing.assert_allclose(goal_inputs[0], target)


def test_cbf_keeps_command_within_obstacle_constraint():
    # Drone and obstacle positions are in metres, even though telemetry is mm.
    velocity = cbf.cbf_controller([0, 0], [1, 0], [[0.6, 0]])
    assert np.linalg.norm(velocity) <= cbf.MAX_SPEED + 1e-6
    assert velocity[0] <= cbf.ALPHA * (0.6 - cbf.D_OBS) + 1e-6


@pytest.mark.parametrize('altitude, vz, expected', [
    (1.0, 0.0, 0.0),
    (1.0, -0.2, 0.1),  # Arrest descent before an altitude error develops.
    (1.0, 0.2, -0.1),  # Brake upward motion at the target.
    (0.95, 0.0, 0.15),
    (-10.0, -0.2, cbf.MAX_VERTICAL_SPEED),  # Preserve the configured limit.
    (10.0, 0.2, -cbf.MAX_VERTICAL_SPEED),
])
def test_altitude_velocity_damps_vertical_motion(altitude, vz, expected):
    assert cbf.altitude_velocity(altitude, vz) == pytest.approx(expected)


@pytest.mark.parametrize('rate', [0.0, -10.0, float('nan'), float('inf')])
def test_invalid_controller_rate_prevents_flight(monkeypatch, rate):
    node = SimpleNamespace(
        crazyflies=[object()], has_parameter=lambda name: True,
        get_parameter=lambda name: SimpleNamespace(value=rate))
    monkeypatch.setattr(cbf, 'Crazyswarm', lambda: SimpleNamespace(
        allcfs=node, timeHelper=None))
    with pytest.raises(ValueError, match='control_rate_hz'):
        cbf.main()


@pytest.mark.parametrize('target', [
    [], [1.0], [1.0, 2.0, 3.0], [[1.0, 2.0]],
    [float('nan'), 0.0], [0.0, float('inf')],
])
def test_invalid_target_prevents_flight(monkeypatch, target):
    # No flight interfaces: malformed goals must be rejected before arming/setup.
    parameters = {'control_rate_hz': 50.0, 'target_position': target}
    node = SimpleNamespace(
        crazyflies=[object()], has_parameter=lambda name: True,
        get_parameter=lambda name: SimpleNamespace(value=parameters[name]))
    monkeypatch.setattr(cbf, 'Crazyswarm', lambda: SimpleNamespace(
        allcfs=node, timeHelper=None))
    with pytest.raises(ValueError, match='target_position'):
        cbf.main()


@pytest.mark.parametrize('touchdown_confirmed', [True, False])
def test_service_landing_handoff_and_disarm(monkeypatch, touchdown_confirmed):
    clock, commands = [0.0], []
    state = {'pose': (np.array([0.0, 0.0, 1.0]), 0.0, 'mocap'),
             'received_at': 0.0, 'velocity_z': 0.0}

    def sleep(duration):
        commands.append(('sleep', duration))
        clock[0] += duration
        state['received_at'] = clock[0]
        if touchdown_confirmed and any(c[0] == 'land' for c in commands):
            state['pose'] = (np.array([0.0, 0.0, cbf.TOUCHDOWN_HEIGHT]), 0.0, 'mocap')

    cf = SimpleNamespace(
        cmdVelocityWorld=lambda command, **kw: commands.append(('velocity', command)),
        notifySetpointsStop=lambda **kw: commands.append(('notify', kw)),
        land=lambda **kw: commands.append(('land', kw)),
        arm=lambda value: commands.append(('arm', value)))
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(warning=lambda msg: None))
    monkeypatch.setattr(cbf.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(cbf.rclpy, 'ok', lambda: True)
    cbf.land_with_service(cf, node, SimpleNamespace(sleep=sleep), state, 0.0)
    assert commands[:3] == [
        ('velocity', (0.0, 0.0, 0.0)),
        ('notify', {'remainValidMillisecs': 100}), ('sleep', 0.2)]
    assert commands[3][0] == 'land'
    assert commands[3][1]['targetHeight'] == cbf.TOUCHDOWN_HEIGHT
    assert commands[3][1]['duration'] >= cbf.LAND_DURATION
    assert (('arm', False) in commands) == touchdown_confirmed
