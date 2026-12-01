import math
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import time

import numpy as np
import pytest
import yaml

from crazyflie_control.cascaded_pid import (
    CascadedPIDController, CascadedPIDParameters, ControlCommand, PID, PIDGains,
    legacy_fields,
)
from crazyflie_control.configuration import (
    enabled_configuration, normalize_cf_id, selected_configuration, STATE_LOG_RATES_HZ,
)
from crazyflie_control.state_estimate import (
    decode_state, message_is_fresh, MocapPoseCache, MocapPoseGuard, StateEstimateReader,
    StateEstimateUnavailable,
)
from crazyflie_control.supervisor import SupervisorReader


def firmware_values():
    values = {}
    for group, axes, suffix, gains in (
        ('posCtlPid', ('x', 'y', 'z'), 'K', (2.0, 0.0, 0.0)),
        ('velCtlPid', ('vx', 'vy', 'vz'), 'K', (25.0, 1.0, 0.0)),
        ('pid_attitude', ('roll', 'pitch', 'yaw'), '_k', (6.0, 0.0, 0.0)),
    ):
        for axis in axes:
            for gain, number in zip(('p', 'i', 'd'), gains):
                values[f'{group}.{axis}{suffix}{gain}'] = number
    values.update({'posCtlPid.thrustBase': 36000, 'posCtlPid.thrustMin': 20000})
    return values


@pytest.fixture
def controller():
    return CascadedPIDController(CascadedPIDParameters.from_mapping(firmware_values()))


@pytest.mark.parametrize('value', ['cf3', '/cf3', '3', 3])
def test_cf_id(value):
    assert normalize_cf_id(value) == 'cf3'


def test_selection_enables_only_requested_robot_without_changing_inventory():
    source = yaml.safe_load((Path(__file__).parents[1] / 'config/crazyflies.yaml').read_text())
    source['robots']['cf3']['enabled'] = False  # Exercise a disabled inventory entry.
    chosen = selected_configuration(source, '3')
    assert list(chosen['robots']) == ['cf3']
    assert chosen['robots']['cf3']['enabled']
    assert not source['robots']['cf3']['enabled']
    expected = deepcopy(source)
    expected['robots'] = {'cf3': deepcopy(source['robots']['cf3'])}
    expected['robots']['cf3']['enabled'] = True
    assert chosen == expected
    with pytest.raises(ValueError, match='absent'):
        selected_configuration(source, 'cf9')
    with pytest.raises(ValueError):
        normalize_cf_id('cf3/cmd_vel_legacy')


@pytest.mark.parametrize('rate', STATE_LOG_RATES_HZ)
def test_requested_state_logging_rate_applies_at_all_precedence_levels(rate):
    source = yaml.safe_load((Path(__file__).parents[1] / 'config/crazyflies.yaml').read_text())
    for scope in (source['robot_types']['cf21'], source['robots']['cf3']):
        scope['firmware_logging'] = deepcopy(source['all']['firmware_logging'])
    chosen = selected_configuration(source, 'cf3', str(rate))
    for scope in (chosen['all'], chosen['robot_types']['cf21'], chosen['robots']['cf3']):
        log = scope['firmware_logging']['custom_topics']['state_estimate']
        assert log['frequency'] == rate and isinstance(log['frequency'], int)
        assert log['vars'] == source['all']['firmware_logging']['custom_topics']['state_estimate']['vars']
    assert source['all']['firmware_logging']['custom_topics']['state_estimate']['frequency'] == 50


@pytest.mark.parametrize('rate', [0, -10, 30, 60, 101, 0.5, float('nan'), float('inf'), 'bad'])
def test_unsupported_state_logging_rates_are_rejected(rate):
    with pytest.raises(ValueError, match='state_log_rate_hz'):
        selected_configuration({}, 'cf3', rate)
    with pytest.raises(ValueError, match='state_log_rate_hz'):
        enabled_configuration({}, rate)


@pytest.mark.parametrize('rate', [None, '20'])
def test_swarm_configuration_preserves_source_inventory_and_disabled_logging(rate):
    source = yaml.safe_load(
        (Path(__file__).parents[1] / 'config/crazyflie_single_marker.yaml').read_text())
    source['robots']['cf12']['enabled'] = False
    source['all']['firmware_logging']['custom_topics'].pop('state_estimate', None)
    source['robots']['cf11']['firmware_logging'] = {'enabled': False}
    source['robots']['cf11']['firmware_params'] = {'stabilizer': {'controller': 2}}
    original = deepcopy(source)
    chosen = enabled_configuration(source, rate)
    assert 'cf12' not in chosen['robots']
    assert source['robots']['cf12']['enabled'] is False
    assert source == original
    expected = deepcopy(original)
    expected['robots'] = {name: robot for name, robot in expected['robots'].items()
                          if robot['enabled']}
    assert chosen == expected


def test_hover_is_neutral_with_hover_feedforward(controller):
    command = controller.update([0, 0, 1], [0, 0, 1], [0, 0, 0], [0, 0, 20], 20, 0.02)
    assert command.thrust == 36000
    assert legacy_fields(command) == (0, 0, 36000, 0)


@pytest.mark.parametrize('yaw,target,roll_sign,pitch_sign', [
    (0, [0.1, 0, 0], 0, -1),  # +X: nose pitches forward (legacy pitch negative)
    (0, [0, 0.1, 0], -1, 0),  # +Y: roll left
    (90, [0.1, 0, 0], 1, 0),  # +X lies to the right at 90-degree yaw
    (90, [0, 0.1, 0], 0, -1),
])
def test_world_acceleration_rotates_with_yaw(controller, yaw, target, roll_sign, pitch_sign):
    c = controller.update(target, [0, 0, 0], [0, 0, 0], [0, 0, yaw], yaw, 0.02)
    for rate, sign in ((c.roll_rate_deg_s, roll_sign), (c.pitch_rate_deg_s, pitch_sign)):
        if sign:
            assert rate * sign > 0
        else:
            assert math.isclose(rate, 0, abs_tol=1e-9)


def test_yaw_takes_short_path_across_wrap(controller):
    c = controller.update([0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 179], -179, 0.02)
    assert 0 < c.yaw_rate_deg_s < 20


def test_limits_and_anti_windup(controller):
    for _ in range(500):
        command = controller.update([100, -100, 100], [0, 0, 0], [0, 0, -100],
                                    [-100, 100, 0], 150, 0.02)
        assert 20000 <= command.thrust <= 60000
        assert np.max(np.abs(command.desired_attitude_deg[:2])) <= 20
        assert max(abs(command.roll_rate_deg_s), abs(command.pitch_rate_deg_s),
                   abs(command.yaw_rate_deg_s)) <= 180
    pid = PID(PIDGains(1, 1, 0, 100), -1, 1)
    for _ in range(500):
        pid.update_error(100, 0.02)
    assert pid.update_error(0, 0.02) == 0  # no accumulated command after saturation


def test_wire_signs_for_cpp_and_real_cflib_packer():
    command = ControlCommand(10, 20, 30, 36000, np.zeros(3))
    x, y, thrust, yaw = legacy_fields(command)
    assert (y, -x, -yaw, thrust) == (10, 20, 30, 36000)

    import struct
    Commander = pytest.importorskip('cflib.crazyflie.commander').Commander
    packets = []
    commander = Commander(SimpleNamespace(send_packet=packets.append))
    x, y, thrust, yaw = legacy_fields(command, 'cflib')
    commander.send_setpoint(y, -x, yaw, int(thrust))
    roll, pitch, packet_yaw, thrust = struct.unpack('<fffH', packets[-1].data)
    assert (roll, pitch, -packet_yaw, thrust) == (10, 20, 30, 36000)


@pytest.mark.parametrize('bad', [math.nan, math.inf])
def test_nonfinite_inputs_rejected(controller, bad):
    with pytest.raises(ValueError):
        controller.update([bad, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0], 0, 0.02)
    with pytest.raises(ValueError):
        decode_state([bad] * 9, 1.0)
    values = firmware_values()
    values['posCtlPid.xKp'] = bad
    with pytest.raises(ValueError):
        CascadedPIDParameters.from_mapping(values)


def test_combined_state_units_and_order():
    state = decode_state([1000, -2000, 3000, 4, -5, 179, 100, -200, 300], 12.0)
    np.testing.assert_allclose(state.position, [1, -2, 3])
    np.testing.assert_allclose(state.velocity, [.1, -.2, .3])
    np.testing.assert_allclose(state.attitude_deg, [4, -5, 179])
    assert state.received_at == 12.0
    with pytest.raises(ValueError):
        decode_state([0] * 8, 0)


def test_frozen_log_timestamp_does_not_refresh_state():
    reader = object.__new__(StateEstimateReader)
    reader.state, reader.timestamp, reader.topic = None, None, '/cf3/state_estimate'
    reader.node, reader.max_message_age = None, 0.2
    sample = SimpleNamespace(timestamp=42, values=[0] * 9,
                             header=SimpleNamespace(frame_id='mocap',
                                                    stamp=SimpleNamespace(sec=0, nanosec=0)))
    reader._callback(sample)
    reader.state = decode_state([0] * 9, time.monotonic() - 1)
    reader._callback(sample)
    with pytest.raises(StateEstimateUnavailable, match='stale'):
        reader.snapshot(max_age=0.2)


@pytest.mark.parametrize('index,value', [
    (0, 32768), (1, -32769), (2, 1e20),
    (3, -4.1401385353425715e17), (4, 181), (5, 6.306670231743765e22),
    (6, 32768), (7, -32769), (8, 1e20),
])
def test_impossible_finite_state_fields_are_rejected(index, value):
    values = [0.0] * 9
    values[index] = value
    with pytest.raises(ValueError, match='telemetry range'):
        decode_state(values, 1.0)


def test_real_excessive_tilt_and_yaw_wrap_are_not_filtered():
    for attitude in ([35, -40, 179.999], [-180, 90, -180], [180, -90, 180]):
        state = decode_state([0, 0, 500, *attitude, 0, 0, 0], 1.0)
        np.testing.assert_allclose(state.attitude_deg, attitude)


def test_corrupt_packet_preserves_last_good_sample_expires_and_recovers(monkeypatch):
    clock, warnings = [10.0], []
    monkeypatch.setattr('crazyflie_control.state_estimate.time.monotonic', lambda: clock[0])
    node = SimpleNamespace(
        create_subscription=lambda *args: None,
        get_logger=lambda: SimpleNamespace(warning=lambda text, **kw: warnings.append(text)))
    reader = StateEstimateReader(node, 'cf10', max_message_age=0.3)

    def message(timestamp, values):
        return SimpleNamespace(timestamp=timestamp, values=values, header=SimpleNamespace(
            frame_id='mocap', stamp=SimpleNamespace(sec=0, nanosec=0)))

    good = [296, -353, 110, -2.996, -1.376, 0.328, -39, -23, 303]
    # Exact impossible values from the failed cf10 flight, in wire units.
    corrupt = [295, -26179, 23041, -4.1401385353425715e17,
               -1.0679989531636735e-10, 6.306670231743765e22, -17558, -20906, -19030]
    reader._callback(message(1, corrupt))
    with pytest.raises(StateEstimateUnavailable, match='Waiting'):
        reader.snapshot(0.3)
    reader._callback(message(2, good))
    previous = reader.state
    clock[0] += 0.02
    reader._callback(message(3, corrupt))
    assert reader.snapshot(0.3) is previous
    assert reader.timestamp == 2
    assert reader.state.received_at == 10.0
    assert warnings and 'discarding invalid state sample' in warnings[-1]
    clock[0] += 0.30
    reader._callback(message(4, corrupt))
    with pytest.raises(StateEstimateUnavailable, match='stale'):
        reader.snapshot(0.3)
    reader._callback(message(5, good))
    assert reader.snapshot(0.3).received_at == clock[0]
    assert reader.timestamp == 5


def test_mocap_selects_by_name():
    guard = object.__new__(MocapPoseGuard)
    guard.name, guard.position, guard.received_at = 'cf3', None, None
    guard.node, guard.max_message_age = None, 0.15
    header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0))
    def named(name, x):
        return SimpleNamespace(name=name, pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0, z=0)))
    guard._callback(SimpleNamespace(header=header, poses=[named('cf1', 9), named('cf3', 3)]))
    np.testing.assert_equal(guard.snapshot(), [3, 0, 0])
    guard._callback(SimpleNamespace(header=header, poses=[named('cf1', 10)]))
    np.testing.assert_equal(guard.snapshot(), [3, 0, 0])


def test_shared_mocap_subscription_updates_all_guards_without_refreshing_missing_names():
    subscriptions = []
    node = SimpleNamespace(create_subscription=lambda *args: subscriptions.append(args))
    cache = MocapPoseCache(node, ['cf1', 'cf3'], max_message_age=0.6)
    assert len(subscriptions) == 1 and subscriptions[0][1] == '/poses'
    header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0))

    def named(name, x):
        return SimpleNamespace(name=name, pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0, z=0)))

    cache._callback(SimpleNamespace(header=header, poses=[named('cf1', 1), named('cf3', 3)]))
    np.testing.assert_equal(cache.guards['cf1'].snapshot(0.6), [1, 0, 0])
    np.testing.assert_equal(cache.guards['cf3'].snapshot(0.6), [3, 0, 0])
    before = cache.guards['cf3'].received_at
    cache._callback(SimpleNamespace(header=header, poses=[named('cf1', 2), named('cf3', float('nan'))]))
    np.testing.assert_equal(cache.guards['cf1'].snapshot(0.6), [2, 0, 0])
    assert cache.guards['cf3'].received_at == before
    cache._callback(SimpleNamespace(header=header, poses=[named('cf1', 4)]))
    assert cache.guards['cf3'].received_at == before


def test_queued_old_message_is_rejected_despite_recent_delivery():
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000))
    node = SimpleNamespace(get_clock=lambda: clock)
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=9, nanosec=0)))
    assert not message_is_fresh(node, message, 0.2)
    message.header.stamp = SimpleNamespace(sec=9, nanosec=900_000_000)
    assert message_is_fresh(node, message, 0.2)


def test_supervisor_rejects_frozen_and_malformed_feedback():
    reader = object.__new__(SupervisorReader)
    reader.node, reader.topic = None, '/cf3/supervisor'
    reader.info = reader.timestamp = reader.received_at = None
    sample = SimpleNamespace(timestamp=42, values=[float(SupervisorReader.ARMED)],
                             header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)))
    reader._callback(sample)
    assert reader.snapshot() == SupervisorReader.ARMED
    reader.received_at = time.monotonic() - 1.1
    assert reader.snapshot() == SupervisorReader.ARMED  # Normal 1 Hz interval remains usable.
    reader.received_at = time.monotonic() - 3.1
    reader._callback(sample)
    with pytest.raises(StateEstimateUnavailable):
        reader.snapshot()
    sample.timestamp += 1
    for values in ([float('nan')], [float('inf')], [65536.0], [-1.0], [1.5], [], [1.0, 2.0]):
        sample.values = values
        reader._callback(sample)
        with pytest.raises(StateEstimateUnavailable):
            reader.snapshot()
    sample.values = [float(SupervisorReader.CAN_FLY)]
    reader._callback(sample)
    assert reader.snapshot() == SupervisorReader.CAN_FLY
    with pytest.raises(StateEstimateUnavailable):
        reader.snapshot(newer_than=time.monotonic() + 1)
