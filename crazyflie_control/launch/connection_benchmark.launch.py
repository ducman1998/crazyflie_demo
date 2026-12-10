"""Show traffic for an existing server using the compressed single-marker state log.

The server publishes 11 ROS values: position, two compressed quaternion words,
velocity and body rates. The YAML inventory must match the running server.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('crazyflie_control'))
    return LaunchDescription([
        DeclareLaunchArgument('crazyflies_yaml_file',
                              default_value=str(share / 'config/crazyflie_single_marker.yaml'),
                              description='Same enabled inventory used by the running server'),
        DeclareLaunchArgument('state_log_rate_hz', default_value='50',
                              description='Expected Hz; set to match the running server'),
        DeclareLaunchArgument('sample_count', default_value='3',
                              description='Fresh samples used to estimate the latest rate (>= 2)'),
        DeclareLaunchArgument('state_timeout', default_value='0.3',
                              description='State gap deadline in seconds; match the flight mission'),
        DeclareLaunchArgument('refresh_hz', default_value='5.0'),
        DeclareLaunchArgument('send_zero_velocity', default_value='true', choices=['true', 'false'],
                              description='Send zero world-velocity traffic; disarmed unless arm_drones is enabled'),
        DeclareLaunchArgument('arm_drones', default_value='false', choices=['true', 'false'],
                              description='Arm all enabled drones before load; requires props_removed:=true'),
        DeclareLaunchArgument('props_removed', default_value='false', choices=['true', 'false'],
                              description='Confirm propellers have been physically removed for armed bench'),
        DeclareLaunchArgument('arm_timeout', default_value='5.0',
                              description='Seconds to wait for each arming/disarming stage'),
        DeclareLaunchArgument('command_rate_hz', default_value='50.0',
                              description='Zero world-velocity commands per second per enabled drone'),
        DeclareLaunchArgument('frame_id', default_value='mocap'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        Node(package='crazyflie_control', executable='connection_benchmark',
             name='connection_benchmark', output='screen', sigterm_timeout='30',
             sigkill_timeout='5', parameters=[{
                 'crazyflies_yaml_file': ParameterValue(
                     LaunchConfiguration('crazyflies_yaml_file'), value_type=str),
                 'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool),
                 'send_zero_velocity': ParameterValue(
                     LaunchConfiguration('send_zero_velocity'), value_type=bool),
                 'arm_drones': ParameterValue(LaunchConfiguration('arm_drones'), value_type=bool),
                 'props_removed': ParameterValue(LaunchConfiguration('props_removed'), value_type=bool),
                 'sample_count': ParameterValue(LaunchConfiguration('sample_count'), value_type=int),
                 'frame_id': ParameterValue(LaunchConfiguration('frame_id'), value_type=str),
                 **{name: ParameterValue(LaunchConfiguration(name), value_type=float)
                    for name in ('state_log_rate_hz', 'state_timeout', 'refresh_hz', 'command_rate_hz',
                                 'arm_timeout')},
             }]),
    ])
