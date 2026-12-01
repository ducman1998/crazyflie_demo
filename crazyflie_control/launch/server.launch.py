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
            yaml.safe_load(file), arg('crazyflie_id'), arg('state_log_rate_hz'),
            minimal_logging=arg('minimal_logging') == 'true',
            supervisor_log_rate_hz=arg('supervisor_log_rate_hz'))
    with open(arg('motion_capture_yaml_file'), encoding='utf-8') as file:
        mocap = yaml.safe_load(file)['/motion_capture_tracking']['ros__parameters']
    if arg('motion_capture_host_name'):
        mocap['hostname'] = arg('motion_capture_host_name')
    mocap['topics']['poses'].setdefault('send_position_only', False)
    if arg('single_marker').lower() == 'true':
        if mocap['type'] == 'vrpn':
            raise ValueError('Single-marker tracking requires a raw point-cloud backend, '
                             'such as optitrack; VRPN only provides named trackers')
        mocap['topics']['poses']['send_position_only'] = True
        for robot in robots['robots'].values():
            tracking = robots['robot_types'][robot['type']]['motion_capture']
            tracking.update(enabled=True, tracking='librigidbodytracker',
                            marker='default_single_marker')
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
    diagnostics = {'warnings.frequency': -1.0} if arg('minimal_logging') == 'true' else {}
    forwarding = ({'mocap_forward_rate_hz': float(arg('mocap_forward_rate_hz'))}
                  if arg('backend') == 'cpp' else {})
    nodes.append(Node(
        package=backend, executable='crazyflie_server', name='crazyflie_server',
        parameters=[robots, {
            'control_backend': arg('backend'),
            'firmware_params.query_all_values_on_connect': arg('query_all_values_on_connect') == 'true',
            'poses_qos_deadline': float(mocap['topics']['poses']['qos']['deadline']),
            'robot_description': description,
            **diagnostics,
            **forwarding,
        }], remappings=[] if arg('forward_mocap') == 'true' else
        [('poses', '/crazyflie_server/disabled_poses')], output='screen'))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('crazyflie_control'))
    return LaunchDescription([
        DeclareLaunchArgument('crazyflie_id', default_value='cf1',
                              description='Robot name or numeric ID; enables only this robot'),
        DeclareLaunchArgument('backend', default_value='cpp', choices=['cpp', 'cflib']),
        DeclareLaunchArgument('supervisor_log_rate_hz', default_value='',
                              description='Optional rate override for an existing supervisor log; '
                                          'empty preserves YAML'),
        DeclareLaunchArgument(
            'query_all_values_on_connect', default_value='true', choices=['true', 'false'],
            description='C++: false skips downloading all firmware parameter values for faster startup; '
                        'configured writes and estimator reset still run'),
        DeclareLaunchArgument(
            'state_log_rate_hz', default_value='',
            description='Optional rate override for an existing state_estimate log; empty preserves YAML; '
                        'supported Hz: '
                        + ', '.join(str(rate) for rate in STATE_LOG_RATES_HZ)),
        DeclareLaunchArgument('mocap_forward_rate_hz', default_value='0.0',
                              description='C++ mocap forwarding cap in Hz; 0 forwards every frame'),
        DeclareLaunchArgument('mocap', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'minimal_logging', default_value='false', choices=['true', 'false'],
            description='Stationary debug: remove existing supervisor logs and disable latency probes'),
        DeclareLaunchArgument(
            'forward_mocap', default_value='true', choices=['true', 'false'],
            description='Forward /poses to radios; false isolates a stationary connection benchmark'),
        DeclareLaunchArgument(
            'single_marker', default_value='false', choices=['true', 'false'],
            description='Track one unlabeled marker using default_single_marker geometry '
                        'and forward position only; requires a raw point-cloud backend'),
        DeclareLaunchArgument('motion_capture_host_name', default_value=''),
        DeclareLaunchArgument('crazyflies_yaml_file',
                              default_value=str(share / 'config' / 'crazyflies.yaml')),
        DeclareLaunchArgument('motion_capture_yaml_file',
                              default_value=str(share / 'config' / 'motion_capture.yaml')),
        OpaqueFunction(function=launch_nodes),
    ])
