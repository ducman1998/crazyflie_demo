"""Verify that trajectory flight commands cannot reach excluded API drones."""

from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from crazyflie_control import swarm_high_level_control as flight


def test_sequence_commands_only_enabled_drones(monkeypatch, tmp_path):
    events = []

    class Drone:
        def __init__(self, name, enabled):
            self.prefix = '/' + name
            self.uri = f'radio://0/10/2M/{name}'
            self.enabled = enabled

        def __getattr__(self, action):
            def command(*args, **kwargs):
                assert self.enabled, f'Command sent to disabled drone: {self.prefix}'
                events.append((self.prefix, action, args, kwargs))
            return command

    enabled = Drone('cf15', True)
    disabled = Drone('cf11', False)
    unknown = Drone('cf99', False)

    def reject_broadcast(*args, **kwargs):
        pytest.fail('An all-drone flight command was attempted')

    api = SimpleNamespace(
        crazyflies=[enabled, disabled, unknown],
        crazyfliesByName={'cf15': enabled, 'cf11': disabled, 'cf99': unknown},
        arm=reject_broadcast, startTrajectory=reject_broadcast,
        get_logger=lambda: SimpleNamespace(info=lambda message: None),
        destroy_node=lambda: None)
    monkeypatch.setattr(flight, 'FlightLeds', lambda node, names: SimpleNamespace(
        set_active=lambda active: events.append(('/cf15', 'led', (active,), {}))))
    monkeypatch.setattr(flight, 'Crazyswarm', lambda **kwargs: SimpleNamespace(
        allcfs=api, timeHelper=SimpleNamespace(sleep=lambda seconds: None)))
    monkeypatch.setattr(flight.rclpy, 'shutdown', lambda: None)
    trajectory = SimpleNamespace(duration=1.0, eval=lambda t: SimpleNamespace(pos=np.zeros(3)))
    monkeypatch.setattr(flight, 'load_trajectory', lambda path: trajectory)

    def positions(allcfs, helper, drones):
        assert drones == [enabled]
        return {enabled: np.zeros(3)}

    monkeypatch.setattr(flight, 'check_positions', positions)
    path = tmp_path / 'trajectory.csv'
    path.with_suffix('.yaml').write_text(yaml.safe_dump({
        'takeoff_heights': {'cf15': 0.5}}))
    inventory = tmp_path / 'inventory.yaml'
    inventory.write_text(yaml.safe_dump({'robots': {
        'cf15': {'enabled': True, 'uri': enabled.uri},
        'cf11': {'enabled': False, 'uri': disabled.uri},
    }}))
    monkeypatch.setattr(flight, 'remove_ros_args', lambda: [
        'swarm_high_level_control', str(path), '--crazyflies-yaml-file', str(inventory)])
    flight.main()

    assert [event[1] for event in events] == [
        'uploadTrajectory', 'arm', 'led', 'takeoff', 'goTo', 'startTrajectory', 'land', 'arm', 'led']
    assert events[1][2] == (True,)
    assert events[-2][2] == (False,)
    assert events[5][3]['relative'] is True
    assert [event[2][0] for event in events if event[1] == 'led'] == [True, False]


@pytest.mark.parametrize(('robots', 'handles', 'message'), [
    ({'cf1': {'enabled': False}}, {}, 'No drones are enabled'),
    ({'cf1': {'enabled': True, 'uri': 'expected'}}, {}, 'unavailable'),
    ({'cf1': {'enabled': True, 'uri': 'expected'}},
     {'cf1': SimpleNamespace(uri='different')}, 'URI does not match'),
])
def test_selection_rejects_invalid_inventory_before_commands(robots, handles, message):
    with pytest.raises(RuntimeError, match=message):
        flight.select_enabled_drones(SimpleNamespace(crazyfliesByName=handles), robots)
