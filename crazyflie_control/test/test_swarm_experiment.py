"""Verify persisted experiment data and bounded RViz trails without flight hardware."""

import csv
from types import SimpleNamespace

from builtin_interfaces.msg import Time
import numpy as np
import pytest
from visualization_msgs.msg import Marker
import yaml

from crazyflie_control.state_estimate import StateEstimate
from crazyflie_control.swarm_experiment import SwarmExperiment
from crazyflie_control import swarm_takeoff_land as mission


def state(at, z=0.2):
    return StateEstimate(np.array([1.0, 2.0, z]), np.array([0.0, 0.0, 0.1]),
                         np.array([0.0, 0.0, 30.0]), at, 'mocap')


def test_save_preserves_samples_settings_and_standalone_plot(tmp_path, monkeypatch):
    experiment = SwarmExperiment(tmp_path, 'mocap', ['cf2', 'cf10'])
    experiment.start({'takeoff_height': 1.0})
    started = experiment.started_at
    experiment.record('cf2', state(started - 0.1), 0, 'ground')
    experiment.record('cf2', state(started + 0.1), 10, 'ascending',
                      mocap=[1.0, 2.0, 0.21], reference_z=0.3, command_vz=0.2)
    experiment.record('cf2', state(started + 0.1), 11, 'ascending')
    experiment.record('cf2', state(started + 0.2, 0.4), 20, 'ascending')
    monkeypatch.setattr('crazyflie_control.swarm_experiment.time',
                        SimpleNamespace(monotonic=lambda: started + 1))
    experiment.finish('completed', final_state={'cf2': {'phase': 'landed'}})
    experiment.record('cf2', state(started + 2), 30, 'landed')
    directory = experiment.save()
    with (directory / 'telemetry.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 2
    assert float(rows[0]['time_s']) == pytest.approx(0.1)
    assert float(rows[0]['mocap_z_m']) == 0.21
    assert float(rows[0]['command_vz_m_s']) == 0.2
    assert rows[1]['mocap_z_m'] == ''
    metadata = yaml.safe_load((directory / 'experiment.yaml').read_text())
    assert metadata['status'] == 'completed'
    assert metadata['settings']['takeoff_height'] == 1.0
    assert metadata['samples_per_drone'] == {'cf2': 2, 'cf10': 0}
    assert metadata['final_state']['cf2']['phase'] == 'landed'
    assert (directory / 'overview.png').read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
    assert experiment.save() == directory


def test_plot_failure_keeps_csv_and_records_the_error(tmp_path, monkeypatch):
    experiment = SwarmExperiment(tmp_path, 'world', ['cf2'])
    experiment.start({})
    experiment.record('cf2', state(experiment.started_at + 0.1), 10, 'descending')
    experiment.finish('interrupted', 'Ctrl-C')

    def failed_plot():
        raise RuntimeError('plot unavailable')

    monkeypatch.setattr(experiment, '_save_plot', failed_plot)
    directory = experiment.save()
    assert (directory / 'telemetry.csv').exists()
    metadata = yaml.safe_load((directory / 'experiment.yaml').read_text())
    assert metadata['status'] == 'interrupted' and metadata['error'] == 'Ctrl-C'
    assert metadata['plot_error'] == 'plot unavailable'


def test_rviz_trail_keeps_only_latest_200_points_without_truncating_recording(tmp_path):
    experiment = SwarmExperiment(tmp_path, 'world', ['cf2'])
    assert experiment.markers(Time()).markers[0].action == Marker.DELETE
    experiment.start({})
    count = 3 * experiment.MAX_TRAIL_POINTS
    for index in range(count):
        experiment.record('cf2', state(experiment.started_at + index + 1, index / 1000),
                          index, 'ascending')
    marker = experiment.markers(Time(sec=12)).markers[0]
    assert marker.type == Marker.LINE_STRIP and marker.action == Marker.ADD
    assert marker.header.frame_id == 'world' and marker.header.stamp.sec == 12
    assert len(marker.points) == 200
    assert [point.z for point in marker.points] == [
        index / 1000 for index in range(count - 200, count)]
    assert len(experiment.rows) == count


@pytest.mark.parametrize('interrupted', [False, True])
def test_main_saves_before_destroying_node_on_escape_or_interrupt(monkeypatch, interrupted):
    events = []

    def run():
        events.append('run')
        if interrupted:
            raise InterruptedError('cancelled')

    node = SimpleNamespace(
        run=run, stop_requested=False,
        wait_for_escape=lambda: events.append('escape'),
        save_experiment=lambda: events.append('save'),
        destroy_node=lambda: events.append('destroy'))
    monkeypatch.setattr(mission, 'SwarmTakeoffLand', lambda: node)
    monkeypatch.setattr(mission.signal, 'signal', lambda *args: None)
    monkeypatch.setattr(mission.rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(mission.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(mission.rclpy, 'shutdown', lambda: events.append('shutdown'))
    mission.main()
    assert events == (['run'] if interrupted else ['run', 'escape']) + [
        'save', 'destroy', 'shutdown']
