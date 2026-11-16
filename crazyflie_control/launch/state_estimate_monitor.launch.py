from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('crazyflie_id', default_value='cf1'),
        Node(package='crazyflie_control', executable='state_estimate_monitor',
             name='state_estimate_monitor', output='screen',
             parameters=[{'crazyflie_id': ParameterValue(
                 LaunchConfiguration('crazyflie_id'), value_type=str)}]),
    ])
