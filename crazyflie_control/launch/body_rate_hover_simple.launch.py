"""Run the simplified mission with an already running C++ server."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments, parameters = [], {}
    for name, default, kind in (
        ('crazyflie_id', 'cf1', str),
        ('takeoff_height', '1.0', float),
        ('hover_duration', '3.0', float),
        ('control_rate_hz', '50.0', float),
    ):
        arguments.append(DeclareLaunchArgument(name, default_value=default))
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=kind)
    parameters['tracking_duration'] = parameters.pop('hover_duration')
    return LaunchDescription(arguments + [Node(
        package='crazyflie_control', executable='body_rate_hover_simple',
        name='body_rate_hover_simple', output='screen', parameters=[parameters],
        sigterm_timeout='8', sigkill_timeout='5',
    )])
