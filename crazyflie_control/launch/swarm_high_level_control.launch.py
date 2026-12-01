"""Fly an uploaded trajectory and display mocap positions and trails in RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('crazyflie_control'))
    return LaunchDescription([
        DeclareLaunchArgument('trajectory_file',
                              default_value=str(Path.cwd() / 'trajectories/trajectory.csv'),
                              description='Shared CSV; takeoff heights are read from matching YAML'),
        DeclareLaunchArgument('timescale', default_value='1.0'),
        DeclareLaunchArgument('crazyflies_yaml_file',
                              default_value=str(share / 'config/crazyflie_single_marker.yaml'),
                              description='Use the same inventory as the running server'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config_file', default_value=str(share / 'rviz/swarm.rviz')),
        Node(
            package='crazyflie_control', executable='swarm_visualization',
            condition=IfCondition(LaunchConfiguration('rviz')),
            parameters=[{
                'crazyflies_yaml_file': ParameterValue(
                    LaunchConfiguration('crazyflies_yaml_file'), value_type=str),
                'frame_id': 'mocap', 'position_source': 'tf',
            }], output='screen'),
        Node(
            package='rviz2', executable='rviz2', name='trajectory_rviz',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', LaunchConfiguration('rviz_config_file'), '-f', 'mocap'],
            output='screen'),
        Node(
            package='crazyflie_control', executable='swarm_high_level_control',
            arguments=[LaunchConfiguration('trajectory_file'),
                       '--timescale', LaunchConfiguration('timescale'),
                       '--crazyflies-yaml-file', LaunchConfiguration('crazyflies_yaml_file')],
            output='screen', emulate_tty=True),
    ])
