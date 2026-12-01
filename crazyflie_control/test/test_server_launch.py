"""Resolve server launch files and inspect node parameters without using hardware."""

from pathlib import Path
import runpy

import ament_index_python.packages
from launch import LaunchContext
from launch.actions import ExecuteProcess, OpaqueFunction
import launch_ros.actions
import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]


def configured_nodes(monkeypatch, launch_file, **arguments):
    get_share = ament_index_python.packages.get_package_share_directory
    monkeypatch.setattr(
        ament_index_python.packages, 'get_package_share_directory',
        lambda name: str(PACKAGE) if name == 'crazyflie_control' else get_share(name))
    nodes = []

    def capture_node(**kwargs):
        nodes.append(kwargs)
        # OnProcessExit requires a process action. Never execute it in this
        # configuration-only traversal.
        return ExecuteProcess(cmd=['/bin/true'])

    monkeypatch.setattr(launch_ros.actions, 'Node', capture_node)
    launch_file = runpy.run_path(str(PACKAGE / 'launch' / launch_file))
    context = LaunchContext()
    context.launch_configurations.update(arguments)

    def visit(entity):
        if isinstance(entity, ExecuteProcess):
            return
        for child in entity.visit(context) or []:
            visit(child)

    visit(launch_file['generate_launch_description']())
    return {node.get('name', node['executable']): node for node in nodes}


def test_standard_server_defaults_to_vendor_pose_tracking(monkeypatch):
    nodes = configured_nodes(monkeypatch, 'server.launch.py', crazyflie_id='cf3')
    mocap = nodes['motion_capture_tracking']['parameters'][0]
    robots = nodes['crazyflie_server']['parameters'][0]
    assert mocap['type'] == 'vrpn'
    assert mocap['topics']['poses']['send_position_only'] is False
    assert mocap['rigid_bodies'] == {}
    assert robots['robot_types']['cf21']['motion_capture']['tracking'] == 'vendor'


def test_trajectory_launch_passes_inventory_to_flight_controller(monkeypatch, tmp_path):
    path = str(tmp_path / 'selected_inventory.yaml')
    nodes = configured_nodes(
        monkeypatch, 'swarm_high_level_control.launch.py', crazyflies_yaml_file=path)
    arguments = nodes['swarm_high_level_control']['arguments']
    assert arguments[-2] == '--crazyflies-yaml-file'
    context = LaunchContext()
    context.launch_configurations['crazyflies_yaml_file'] = path
    assert arguments[-1].perform(context) == path


@pytest.mark.parametrize('backend', ['cpp', 'cflib'])
def test_single_marker_launch_configures_enabled_swarm(monkeypatch, backend):
    nodes = configured_nodes(
        monkeypatch, 'server_single_marker.launch.py', backend=backend,
        motion_capture_host_name='192.168.1.142', state_log_rate_hz='100',
        mocap_forward_rate_hz='20')
    mocap = nodes['motion_capture_tracking']['parameters'][0]
    server = nodes['crazyflie_server']
    robots = server['parameters'][0]
    assert mocap['type'] == 'optitrack'
    assert mocap['hostname'] == '192.168.1.142'
    assert mocap['topics']['poses']['send_position_only'] is True
    inventory = yaml.safe_load((PACKAGE / 'config/crazyflie_single_marker.yaml').read_text())
    enabled = {name: robot for name, robot in inventory['robots'].items() if robot['enabled']}
    assert len(enabled) > 1
    assert set(robots['robots']) == set(enabled) == set(mocap['rigid_bodies'])
    assert len(mocap['marker_configurations']['default_single_marker']['points']) == 1
    for name, robot in robots['robots'].items():
        assert robot['enabled'] is True
        assert robot['uri'] == enabled[name]['uri']
        tracking = robots['robot_types'][robot['type']]['motion_capture']
        assert tracking['enabled'] is True
        assert tracking['tracking'] == 'librigidbodytracker'
        assert mocap['rigid_bodies'][name] == {
            'initial_position': enabled[name]['initial_position'],
            'marker': 'default_single_marker', 'dynamics': tracking['dynamics'],
        }
        assert robot.get('firmware_logging') == enabled[name].get('firmware_logging')
    assert robots['all']['firmware_logging'] == inventory['all']['firmware_logging']
    assert server['package'] == {'cpp': 'crazyflie_server_cpp', 'cflib': 'crazyflie_server_py'}[backend]
    assert server['parameters'][1]['poses_qos_deadline'] == 100.0
    if backend == 'cpp':
        assert server['parameters'][1]['mocap_forward_rate_hz'] == 20.0
    else:
        assert 'mocap_forward_rate_hz' not in server['parameters'][1]


def test_single_marker_launch_excludes_disabled_robots_and_preserves_positions(monkeypatch, tmp_path):
    inventory = yaml.safe_load((PACKAGE / 'config/crazyflie_single_marker.yaml').read_text())
    inventory['robots']['cf12']['enabled'] = False
    inventory['robots']['cf11']['enabled'] = True
    inventory['robots']['cf13']['enabled'] = True
    inventory['robots']['cf11']['initial_position'] = [1.0, 2.0, 0.1]
    inventory['robots']['cf13']['initial_position'] = [-1.0, -2.0, 0.2]
    path = tmp_path / 'swarm.yaml'
    path.write_text(yaml.safe_dump(inventory))
    nodes = configured_nodes(
        monkeypatch, 'server_single_marker.launch.py', crazyflies_yaml_file=str(path))
    mocap = nodes['motion_capture_tracking']['parameters'][0]
    robots = nodes['crazyflie_server']['parameters'][0]['robots']
    assert 'cf12' not in robots
    assert 'cf12' not in mocap['rigid_bodies']
    enabled = {name for name, robot in inventory['robots'].items() if robot['enabled']}
    assert set(robots) == set(mocap['rigid_bodies']) == enabled
    for name in ('cf11', 'cf13'):
        assert mocap['rigid_bodies'][name]['initial_position'] == inventory['robots'][name]['initial_position']
    assert yaml.safe_load(path.read_text()) == inventory


def test_single_marker_launch_rejects_empty_swarm(monkeypatch, tmp_path):
    inventory = yaml.safe_load((PACKAGE / 'config/crazyflie_single_marker.yaml').read_text())
    for robot in inventory['robots'].values():
        robot['enabled'] = False
    path = tmp_path / 'disabled.yaml'
    path.write_text(yaml.safe_dump(inventory))
    with pytest.raises(ValueError, match='at least one enabled robot'):
        configured_nodes(
            monkeypatch, 'server_single_marker.launch.py', crazyflies_yaml_file=str(path))


def test_single_marker_launch_supports_external_mocap(monkeypatch):
    nodes = configured_nodes(monkeypatch, 'server_single_marker.launch.py', mocap='false')
    assert set(nodes) == {'crazyflie_server'}
    assert len(nodes['crazyflie_server']['parameters'][0]['robots']) > 1


def test_single_marker_launch_rejects_vrpn_config(monkeypatch):
    with pytest.raises(ValueError, match='raw point-cloud backend'):
        configured_nodes(
            monkeypatch, 'server_single_marker.launch.py',
            motion_capture_yaml_file=str(PACKAGE / 'config' / 'motion_capture.yaml'))


@pytest.mark.parametrize('launch_file', ['swarm_rotate_land.launch.py', 'swarm_takeoff_land.launch.py'])
@pytest.mark.parametrize('rate', ['0.5', '15', '25.5', '200'])
def test_mission_launch_applies_command_rate_override(monkeypatch, launch_file, rate):
    nodes = configured_nodes(monkeypatch, launch_file, control_rate_hz=rate)
    parameters = nodes['swarm_takeoff_land']['parameters']
    overrides = {key: value for item in parameters if isinstance(item, dict)
                 for key, value in item.items()}
    assert overrides['control_rate_hz'] == float(rate)
    assert isinstance(overrides['control_rate_hz'], float)


@pytest.mark.parametrize('launch_file', ['swarm_rotate_land.launch.py', 'swarm_takeoff_land.launch.py'])
@pytest.mark.parametrize('rate', ['0', '-1', 'nan', 'inf', 'invalid'])
def test_mission_launch_rejects_unsupported_command_rate(monkeypatch, launch_file, rate):
    with pytest.raises(ValueError, match='control_rate_hz must be finite and positive'):
        configured_nodes(monkeypatch, launch_file, control_rate_hz=rate)


@pytest.mark.parametrize('launch_file', ['swarm_rotate_land.launch.py', 'swarm_takeoff_land.launch.py'])
def test_mission_launch_preserves_parameter_file_command_rate(monkeypatch, tmp_path, launch_file):
    path = tmp_path / 'mission.yaml'
    original = {'swarm_takeoff_land': {'ros__parameters': {'control_rate_hz': 25.0}}}
    path.write_text(yaml.safe_dump(original))
    nodes = configured_nodes(monkeypatch, launch_file, params_file=str(path))
    parameters = nodes['swarm_takeoff_land']['parameters']
    assert not any('control_rate_hz' in item for item in parameters if isinstance(item, dict))
    assert yaml.safe_load(path.read_text()) == original
