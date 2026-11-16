"""Take off, fly one circle, and land using an already running C++ server."""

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
        ('tracking_duration', '10.0', float),
        ('circle_radius', '1.0', float),
        ('control_rate_hz', '50.0', float),
    ):
        description = ('Circle radius in metres; must be finite and positive'
                       if name == 'circle_radius' else '')
        arguments.append(DeclareLaunchArgument(name, default_value=default,
                                              description=description))
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=kind)
    return LaunchDescription(arguments + [Node(
        package='crazyflie_control', executable='body_rate_circle_demo',
        name='body_rate_circle_demo', output='screen', parameters=[parameters],
        sigterm_timeout='8', sigkill_timeout='5',
    )])
