"""Take off, rotate the formation around its center, then land in place."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from crazyflie_control.launch_helpers import control_rate_override


def launch_mission(context):
    mission = Node(
        package='crazyflie_control', executable='swarm_rotate_land', name='swarm_takeoff_land',
        parameters=[LaunchConfiguration('params_file'),
                    control_rate_override(LaunchConfiguration('control_rate_hz').perform(context)), {
            name: ParameterValue(LaunchConfiguration(name), value_type=str)
            for name in ('crazyflies_yaml_file', 'frame_id', 'experiment_directory')}, {
            'supervisor_timeout': ParameterValue(
                LaunchConfiguration('supervisor_timeout'), value_type=float),
            'altitude_layers': ParameterValue(LaunchConfiguration('altitude_layers'), value_type=int),
            'altitude_layer_spacing': ParameterValue(
                LaunchConfiguration('altitude_layer_spacing'), value_type=float)}, {
            'rotation_rounds': ParameterValue(LaunchConfiguration('rotation_rounds'), value_type=int),
            **{name: ParameterValue(LaunchConfiguration(name), value_type=float)
               for name in ('rotation_period', 'rotation_duration', 'rotation_ramp_duration',
                            'max_horizontal_speed', 'max_rotation_acceleration')},
        }],
        output='screen', emulate_tty=True,
        # Recovery can need landing + firmware flying hysteresis for every drone.
        sigterm_timeout='120', sigkill_timeout='10')
    return [
        RegisterEventHandler(OnProcessExit(
            target_action=mission,
            on_exit=[EmitEvent(event=Shutdown(reason='Swarm experiment saved and closed'))])),
        mission,
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('crazyflie_control'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'crazyflies_yaml_file',
            default_value=str(share / 'config/crazyflie_single_marker.yaml'),
            description='Use the same enabled inventory and initial positions as the swarm server'),
        DeclareLaunchArgument('params_file',
                              default_value=str(share / 'config/swarm_takeoff_land.yaml')),
        DeclareLaunchArgument('frame_id', default_value='mocap'),
        DeclareLaunchArgument('control_rate_hz', default_value='',
                              description='Finite positive velocity command Hz; empty uses params_file'),
        DeclareLaunchArgument('altitude_layers', default_value='1', choices=['1', '2', '3', '4', '5'],
                              description='Number of flight altitude layers, assigned by initial XY'),
        DeclareLaunchArgument('altitude_layer_spacing', default_value='0.15',
                              description='Vertical distance between layers in metres'),
        DeclareLaunchArgument('supervisor_timeout', default_value='3.0',
                              description='Supervisor freshness timeout in seconds; use 3.0 at 1 Hz'),
        DeclareLaunchArgument('rotation_rounds', default_value='2'),
        DeclareLaunchArgument('rotation_period', default_value='5.0',
                              description='Requested average seconds per round, including speed ramps'),
        DeclareLaunchArgument(
            'rotation_duration', default_value='0.0',
            description='Optional total rotation time override; 0 uses rounds times rotation_period'),
        DeclareLaunchArgument('rotation_ramp_duration', default_value='1.0'),
        DeclareLaunchArgument('max_horizontal_speed', default_value='0.75',
                              description='XY command speed limit for this rotation mission (m/s)'),
        DeclareLaunchArgument('max_rotation_acceleration', default_value='3.0',
                              description='Outer drone reference acceleration limit (m/s^2)'),
        DeclareLaunchArgument(
            'experiment_directory', default_value=str(Path.cwd() / 'experiments'),
            description='Parent folder for saved CSV telemetry, overview plots and run settings'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config_file',
                              default_value=str(share / 'rviz/swarm.rviz')),
        OpaqueFunction(function=launch_mission),
        Node(
            package='crazyflie_control', executable='swarm_visualization',
            parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=str)
                         for name in ('crazyflies_yaml_file', 'frame_id', 'params_file')}],
            output='screen'),
        Node(
            package='rviz2', executable='rviz2', name='swarm_rviz',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', LaunchConfiguration('rviz_config_file'),
                       '-f', LaunchConfiguration('frame_id')], output='screen'),
    ])
