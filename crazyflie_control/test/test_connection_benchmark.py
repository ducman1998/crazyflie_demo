"""Receive-rate calculations without radios or a server."""

import pytest
from types import SimpleNamespace
from threading import Lock
from builtin_interfaces.msg import Time

from crazyflie_control.connection_benchmark import ConnectionBenchmark
from crazyflie_control.lib.connection_stats import connection_inventory, radio_summary, StateRate
from crazyflie_control.lib.state_estimate import StateEstimateUnavailable
from crazyflie_control.lib.supervisor import SupervisorReader


def inventory():
    return {'robots': {
        'cf10': {'enabled': True, 'uri': 'radio://1/20/2M/E7E7E7E70A'},
        'cf1': {'enabled': True, 'uri': 'radio://0/10/2M/E7E7E7E701'},
        'cf2': {'enabled': True, 'uri': 'radio://0/10/2M/E7E7E7E702'},
        'cf3': {'enabled': False, 'uri': 'invalid'},
    }}


def test_inventory_uses_enabled_uri_groups_without_requiring_initial_positions():
    drones = connection_inventory(inventory())
    assert [drone.name for drone in drones] == ['cf1', 'cf2', 'cf10']
    assert [drone.radio for drone in drones] == [0, 0, 1]
    assert [drone.channel for drone in drones] == [10, 10, 20]


@pytest.mark.parametrize('uri', ['usb://0', 'radio://*/10/2M/E7E7E7E701',
                                'radio://0/126/2M/E7E7E7E701'])
def test_inventory_rejects_ambiguous_or_invalid_radio_assignments(uri):
    config = inventory()
    config['robots']['cf1']['uri'] = uri
    with pytest.raises(ValueError, match='expected radio://'):
        connection_inventory(config)


def test_inventory_rejects_duplicate_connections_and_empty_runs():
    config = inventory()
    config['robots']['cf2']['uri'] = config['robots']['cf1']['uri']
    with pytest.raises(ValueError, match='duplicate enabled radio URI'):
        connection_inventory(config)
    for robot in config['robots'].values():
        robot['enabled'] = False
    with pytest.raises(ValueError, match='at least one enabled'):
        connection_inventory(config)


def test_last_three_samples_respond_to_gaps_and_keep_timeout_evidence_after_recovery():
    tracker = StateRate(0)
    for tick, now in enumerate((0, 0.02, 0.04)):
        tracker.add(now, tick)
    row = tracker.snapshot(0.04, 50, 0.9)
    assert row['fresh_hz'] == pytest.approx(50)
    assert row['healthy']
    assert row['last_gap_ms'] == pytest.approx(20)
    assert tracker.snapshot(0.10, 50, 0.9)['fresh_hz'] < 50
    silent = tracker.snapshot(0.36, 50, 0.9)
    assert silent['fresh_hz'] == silent['received_hz'] == 0
    assert silent['age_ms'] == pytest.approx(320)
    assert silent['timeout_gaps'] == 1 and not silent['healthy']
    for tick, now in enumerate((0.36, 0.38, 0.40), start=3):
        tracker.add(now, tick)
    recovered = tracker.snapshot(0.40, 50, 0.9)
    assert recovered['fresh_hz'] == pytest.approx(50) and recovered['healthy']
    assert recovered['max_gap_ms'] == pytest.approx(320)
    assert recovered['timeout_gaps'] == 1
    tracker.add(0.46, 6)
    assert tracker.snapshot(0.46, 50, 0.9)['fresh_hz'] == pytest.approx(25)


def test_duplicates_stale_and_malformed_packets_do_not_hide_bad_fresh_rate():
    tracker = StateRate(0)
    tracker.add(0.1, 100)
    tracker.add(0.2, 100)  # repeat
    tracker.add(0.3, 200, stale=True)
    tracker.add(0.4, 300, malformed=True)
    tracker.add(0.5, 100)  # non-consecutive replay
    row = tracker.snapshot(0.5, 10, 0.9)
    assert row['received_hz'] == pytest.approx(10) and row['fresh_hz'] == 0
    assert (row['duplicate'], row['stale'], row['malformed']) == (2, 1, 1)
    # A frozen timestamp stays frozen even after duplicate history expires.
    tracker.add(5, 100)
    assert tracker.snapshot(5, 10, 0.9)['fresh_hz'] == 0
    tracker.add(5.1, 0)  # firmware timestamp wrap/reboot must not break monitoring
    tracker.add(5.2, 1)
    tracker.add(5.3, 2)
    assert tracker.snapshot(5.3, 10, 0.9)['fresh_hz'] == pytest.approx(10)


def test_radio_summary_includes_missing_drones_in_minimum_and_expected_load():
    drones = connection_inventory(inventory())
    trackers = {drone.name: StateRate(0) for drone in drones}
    for tick in range(1, 51):
        trackers['cf1'].add(tick / 50, tick)
        trackers['cf10'].add(tick / 50, tick)
    rows = {name: tracker.snapshot(1, 50, 0.9) for name, tracker in trackers.items()}
    radio0, radio1 = radio_summary(drones, rows, 50)
    assert radio0['fresh_hz'] == pytest.approx(50) and radio0['expected_hz'] == 100
    assert radio0['min_drone_hz'] == 0 and radio0['healthy'] == 1
    assert radio1['fresh_hz'] == radio1['min_drone_hz'] == pytest.approx(50)
    assert radio1['healthy'] == 1


def test_zero_velocity_load_sends_only_with_fresh_disarmed_feedback_for_every_drone():
    messages = {'cf1': [], 'cf2': []}
    flags = {'cf1': 0, 'cf2': SupervisorReader.ARMED}

    def feedback(name):
        value = flags[name]
        if value is None:
            raise StateEstimateUnavailable('stale supervisor')
        return value

    node = SimpleNamespace(
        commands_enabled=True, traffic_status='', commanded_names=set(),
        settings={'command_rate_hz': 50.0, 'frame_id': 'mocap', 'arm_drones': False},
        supervisors={name: SimpleNamespace(snapshot=lambda name=name: feedback(name)) for name in messages},
        command_publishers={name: SimpleNamespace(publish=items.append) for name, items in messages.items()},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=10))))
    ConnectionBenchmark.publish_zero_velocity(node)
    assert not any(messages.values()) and 'armed/flying' in node.traffic_status
    flags['cf2'] = None
    ConnectionBenchmark.publish_zero_velocity(node)
    assert not any(messages.values()) and 'stale supervisor' in node.traffic_status
    flags['cf2'] = 0
    ConnectionBenchmark.publish_zero_velocity(node)
    assert node.commanded_names == {'cf1', 'cf2'}
    for items in messages.values():
        assert len(items) == 1
        message = items[0]
        assert (message.vel.x, message.vel.y, message.vel.z, message.yaw_rate) == (0, 0, 0, 0)
        assert message.header.stamp.sec == 10


def test_armed_zero_velocity_waits_for_verified_arming_and_stops_on_lost_supervisor():
    messages = []
    flags = [SupervisorReader.ARMED | SupervisorReader.CAN_FLY]

    def snapshot():
        if flags[0] is None:
            raise StateEstimateUnavailable('stale supervisor')
        return flags[0]

    node = SimpleNamespace(
        commands_enabled=True, armed_bench_active=False, armed_bench_error=None,
        traffic_status='', commanded_names=set(),
        settings={'command_rate_hz': 25.0, 'frame_id': 'mocap', 'arm_drones': True},
        supervisors={'cf1': SimpleNamespace(snapshot=snapshot, check_faults=SupervisorReader.check_faults)},
        command_publishers={'cf1': SimpleNamespace(publish=messages.append)},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=10))))
    ConnectionBenchmark.publish_zero_velocity(node)
    assert not messages
    node.armed_bench_active = True
    ConnectionBenchmark.publish_zero_velocity(node)
    assert len(messages) == 1 and messages[0].vel.z == 0
    flags[0] = None
    ConnectionBenchmark.publish_zero_velocity(node)
    assert len(messages) == 1 and not node.commands_enabled
    assert node.armed_bench_error == 'stale supervisor'




def test_benchmark_receive_validates_compressed_state_like_flight_reader(monkeypatch):
    now = [1.0]
    monkeypatch.setattr('crazyflie_control.connection_benchmark.time.monotonic', lambda: now[0])
    tracker = StateRate(0, sample_count=3, deadline_s=0.3)
    node = SimpleNamespace(
        lock=Lock(), trackers={'cf1': tracker}, settings={'state_timeout': 0.3},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(now[0] * 1e9))))

    def receive(stamp, values):
        message = SimpleNamespace(timestamp=stamp, values=values,
                                  header=SimpleNamespace(stamp=Time()))
        ConnectionBenchmark.receive(node, 'cf1', message)
        now[0] += 0.02

    valid = [0, 0, 500, 0, 49152, 0, 0, 0, 100, -200, 300]
    for stamp in range(3):
        receive(stamp, valid)
    row = tracker.snapshot(now[0], 50, 0.9)
    assert row['fresh'] == 3 and row['malformed'] == 0 and row['healthy']
    receive(3, [0] * 9)  # legacy layout
    receive(4, valid[:3] + [65536] + valid[4:])  # corrupt quaternion word
    receive(5, valid[:-1] + [float('nan')])
    row = tracker.snapshot(now[0], 50, 0.9)
    assert row['fresh'] == 3 and row['malformed'] == 3
