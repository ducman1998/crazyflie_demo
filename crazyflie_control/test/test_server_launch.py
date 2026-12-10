"""Resolve server launch files and inspect node parameters without using hardware."""

from pathlib import Path
from copy import deepcopy
import runpy

import ament_index_python.packages
from launch import LaunchContext
from launch.actions import ExecuteProcess
import launch_ros.actions
import pytest
import yaml

import crazyflie_control.lib.flight_launch as flight_launch_module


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
    monkeypatch.setattr(flight_launch_module, 'Node', capture_node)
    monkeypatch.setattr(flight_launch_module, 'get_package_share_directory',
                        lambda name: str(PACKAGE))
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
        assert robot['firmware_params']['led']['bitmask'] == 0
    expected_logging = deepcopy(inventory['all']['firmware_logging'])
    expected_logging['custom_topics']['state_estimate']['frequency'] = 100
    assert robots['all']['firmware_logging'] == expected_logging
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



@pytest.mark.parametrize('backend', ['cpp', 'cflib'])
def test_server_launch_resets_leds_for_enabled_drones_with_conflicting_inventory(monkeypatch, tmp_path, backend):
    inventory = yaml.safe_load((PACKAGE / 'config/crazyflie_single_marker.yaml').read_text())
    inventory['all']['firmware_params']['led'] = {'bitmask': 191}
    inventory['robot_types']['cf21']['firmware_params'] = {'led': {'bitmask': 128}}
    enabled = next(name for name, robot in inventory['robots'].items() if robot['enabled'])
    disabled = next(name for name, robot in inventory['robots'].items() if not robot['enabled'])
    inventory['robots'][enabled]['firmware_params'] = {'led': {'bitmask': 191}, 'other': {'x': 7}}
    path = tmp_path / 'inventory.yaml'
    path.write_text(yaml.safe_dump(inventory))
    nodes = configured_nodes(monkeypatch, 'server_single_marker.launch.py',
                             backend=backend, crazyflies_yaml_file=str(path))
    robots = nodes['crazyflie_server']['parameters'][0]['robots']
    assert disabled not in robots
    assert all(robot['firmware_params']['led']['bitmask'] == 0 for robot in robots.values())
    assert robots[enabled]['firmware_params']['other']['x'] == 7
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


def test_single_marker_launch_rejects_vrpn_config(monkeypatch, tmp_path):
    path = tmp_path / 'vrpn.yaml'
    path.write_text(yaml.safe_dump({'/motion_capture_tracking': {'ros__parameters': {'type': 'vrpn'}}}))
    with pytest.raises(ValueError, match='raw point-cloud backend'):
        configured_nodes(
            monkeypatch, 'server_single_marker.launch.py',
            motion_capture_yaml_file=str(path))


@pytest.mark.parametrize('mission', [
    'swarm_body_rate_thrust_control', 'swarm_cbf_velocity_control',
    'swarm_takeoff_hover_land', 'swarm_velocity_control',
])
def test_offboard_launch_passes_inventory_and_freshness_to_renderer(monkeypatch, mission):
    inventory = str(PACKAGE / 'config/crazyflie_single_marker.yaml')
    nodes = configured_nodes(monkeypatch, f'{mission}.launch.py',
                             crazyflies_yaml_file=inventory, state_timeout='0.4')
    assert set(nodes) == {mission, 'swarm_visualization', 'swarm_rviz'}
    context = LaunchContext()
    context.launch_configurations.update(crazyflies_yaml_file=inventory, state_timeout='0.4')
    for name in (mission, 'swarm_visualization'):
        parameters = {key: value for group in nodes[name]['parameters'] for key, value in group.items()}
        assert parameters['crazyflies_yaml_file'].evaluate(context) == inventory
        assert parameters['state_timeout'].evaluate(context) == 0.4


@pytest.mark.parametrize('launch_file,executable', [
    ('connection_benchmark.launch.py', 'connection_benchmark'),
    ('state_estimate_monitor.launch.py', 'state_estimate_monitor'),
])
def test_debug_launch_keeps_its_executable(monkeypatch, launch_file, executable):
    nodes = configured_nodes(monkeypatch, launch_file)
    assert nodes[executable]['executable'] == executable
