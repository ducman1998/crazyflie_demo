"""Launch construction shared by the packaged flight demos."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def demo_launch(executable, options=(), default_rviz=None):
    share = Path(get_package_share_directory('crazyflie_control'))
    arguments = [
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/demos.yaml')),
        DeclareLaunchArgument('crazyflie_id', default_value='cf1',
                              description='Selected CF name (cf3) or numeric ID (3)'),
    ]
    parameters = {'crazyflie_id': ParameterValue(LaunchConfiguration('crazyflie_id'), value_type=str)}
    for name, default, kind in options:
        arguments.append(DeclareLaunchArgument(name, default_value=default))
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=kind)
    if executable == 'cbf':
        arguments.append(DeclareLaunchArgument(
            'target_position', default_value='[2.4, -2.4]',
            description='Absolute mocap/world goal [x, y] in metres'))
        parameters['target_position'] = LaunchConfiguration('target_position')
        arguments.append(DeclareLaunchArgument(
            'obstacle_names', default_value="['box1', 'box2', 'box3']"))
        parameters['obstacle_names'] = LaunchConfiguration('obstacle_names')
    actions = [Node(
        package='crazyflie_control', executable=executable,
        name='cbf_node' if executable == 'cbf' else executable,
        parameters=[LaunchConfiguration('params_file'), parameters],
        output='screen', emulate_tty=True,
        sigterm_timeout='8', sigkill_timeout='5')]
    if default_rviz is not None:
        arguments.extend([
            DeclareLaunchArgument('rviz', default_value=default_rviz, choices=['true', 'false']),
            DeclareLaunchArgument('rviz_config_file', default_value=str(share / 'rviz/crazyflie.rviz')),
        ])
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', LaunchConfiguration('rviz_config_file')], output='screen'))
    return LaunchDescription(arguments + actions)
