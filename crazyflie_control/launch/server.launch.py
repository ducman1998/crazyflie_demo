"""Start mocap and Crazyswarm2 for exactly one selected Crazyflie."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from crazyflie_control.configuration import selected_configuration, STATE_LOG_RATES_HZ


def launch_nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    with open(arg('crazyflies_yaml_file'), encoding='utf-8') as file:
        robots = selected_configuration(
            yaml.safe_load(file), arg('crazyflie_id'), arg('state_log_rate_hz'))
    with open(arg('motion_capture_yaml_file'), encoding='utf-8') as file:
        mocap = yaml.safe_load(file)['/motion_capture_tracking']['ros__parameters']
    if arg('motion_capture_host_name'):
        mocap['hostname'] = arg('motion_capture_host_name')
    mocap['topics']['poses']['send_position_only'] = False
    mocap['rigid_bodies'] = {}
    for name, robot in robots['robots'].items():
        robot_type = robots['robot_types'][robot['type']]
        tracking = robot_type['motion_capture']
        if tracking['tracking'] == 'librigidbodytracker':
            mocap['rigid_bodies'][name] = {
                'initial_position': robot['initial_position'],
                'marker': tracking['marker'], 'dynamics': tracking['dynamics'],
            }
    description = (Path(get_package_share_directory('crazyflie_description')) /
                   'urdf' / 'crazyflie_description.urdf').read_text(encoding='utf-8')
    nodes = []
    if arg('mocap').lower() == 'true':
        nodes.append(Node(package='motion_capture_tracking',
                          executable='motion_capture_tracking_node',
                          name='motion_capture_tracking', parameters=[mocap], output='screen'))
    backend = {'cpp': 'crazyflie_server_cpp', 'cflib': 'crazyflie_server_py'}[arg('backend')]
    nodes.append(Node(
        package=backend, executable='crazyflie_server', name='crazyflie_server',
        parameters=[robots, {
            'control_backend': arg('backend'),
            'firmware_params.query_all_values_on_connect': True,
            'poses_qos_deadline': float(mocap['topics']['poses']['qos']['deadline']),
            'robot_description': description,
        }], output='screen'))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('crazyflie_control'))
    return LaunchDescription([
        DeclareLaunchArgument('crazyflie_id', default_value='cf1',
                              description='Robot name or numeric ID; enables only this robot'),
        DeclareLaunchArgument('backend', default_value='cpp', choices=['cpp', 'cflib']),
        DeclareLaunchArgument(
            'state_log_rate_hz', default_value='50',
            description='Combined position/attitude/velocity log rate; supported Hz: '
                        + ', '.join(str(rate) for rate in STATE_LOG_RATES_HZ)),
        DeclareLaunchArgument('mocap', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('motion_capture_host_name', default_value=''),
        DeclareLaunchArgument('crazyflies_yaml_file',
                              default_value=str(share / 'config' / 'crazyflies.yaml')),
        DeclareLaunchArgument('motion_capture_yaml_file',
                              default_value=str(share / 'config' / 'motion_capture.yaml')),
        OpaqueFunction(function=launch_nodes),
    ])
