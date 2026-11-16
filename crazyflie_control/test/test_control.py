import math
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
    normalize_cf_id, selected_configuration, STATE_LOG_RATES_HZ, STATE_VARIABLES,
)
from crazyflie_control.state_estimate import (
    decode_state, message_is_fresh, MocapPoseGuard, StateEstimateReader, StateEstimateUnavailable,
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
    log = chosen['robots']['cf3']['firmware_logging']['custom_topics']['state_estimate']
    assert log['frequency'] == 50 and log['vars'] == STATE_VARIABLES
    supervisor_log = chosen['robots']['cf3']['firmware_logging']['custom_topics']['supervisor']
    assert supervisor_log == {'frequency': 10, 'vars': ['supervisor.info']}
    assert source['all']['firmware_logging']['custom_topics']['state_estimate']['vars'] == STATE_VARIABLES
    with pytest.raises(ValueError, match='absent'):
        selected_configuration(source, 'cf9')
    with pytest.raises(ValueError):
        normalize_cf_id('cf3/cmd_vel_legacy')


@pytest.mark.parametrize('rate', STATE_LOG_RATES_HZ)
def test_requested_state_logging_rate_applies_at_all_precedence_levels(rate):
    source = yaml.safe_load((Path(__file__).parents[1] / 'config/crazyflies.yaml').read_text())
    chosen = selected_configuration(source, 'cf3', str(rate))
    for scope in (chosen['all'], chosen['robot_types']['cf21'], chosen['robots']['cf3']):
        log = scope['firmware_logging']['custom_topics']['state_estimate']
        assert log['frequency'] == rate and isinstance(log['frequency'], int)
        assert log['vars'] == STATE_VARIABLES
    assert source['all']['firmware_logging']['custom_topics']['state_estimate']['frequency'] == 50


@pytest.mark.parametrize('rate', [0, -10, 30, 60, 101, 0.5, float('nan'), float('inf'), 'bad'])
def test_unsupported_state_logging_rates_are_rejected(rate):
    with pytest.raises(ValueError, match='state_log_rate_hz'):
        selected_configuration({}, 'cf3', rate)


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
    reader.received_at = time.monotonic() - 1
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
