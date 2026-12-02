"""Turn common flight settings into ROS launch arguments and start a mission node.

Imported by the swarm *.launch.py files; running this helper alone starts no
flight. flight_launch(executable, extra_arguments=...) creates the launch
arguments, a mission node, a swarm marker publisher, and RViz. The mission checks
readiness and then automatically performs its takeoff, tracking, and landing
sequence. This helper does not start the Crazyflie server or motion capture.

Important shared arguments are crazyflies_yaml_file (enabled drones; use the
same inventory as the server), frame_id (estimator frame, default 'mocap'),
command_mode ('velocity' or 'body_rate'), takeoff_height (meters above measured
ground), takeoff_duration/tracking_duration/land_duration (seconds), and
control_rate_hz (20..100 Hz). max_horizontal_speed and max_vertical_speed are
command limits in m/s. share_tracking_controller=true reuses one tracking
controller while takeoff and landing retain independent controllers.
extra_arguments adds mission settings or replaces shared defaults.
RViz opens by default and shows drone positions and IDs from state estimates.
Set rviz:=false to skip RViz and its marker publisher, or rviz_config_file to
the path of another RViz display configuration.
"""

from collections.abc import Sequence
from dataclasses import fields
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.utilities.type_utils import AllowedTypesType
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from .swarm_flight import FlightOptions


def flight_launch(
    executable: str, *,
    extra_arguments: Sequence[tuple[str, str, AllowedTypesType]] = (),
) -> LaunchDescription:
    share = Path(get_package_share_directory('crazyflie_control'))
    defaults = FlightOptions()
    options = {
        'command_mode': ('velocity', str),
        'share_tracking_controller': ('false', bool),
        'crazyflies_yaml_file': (str(share / 'config/crazyflie_single_marker.yaml'), str),
        'frame_id': ('mocap', str), 'supervisor_timeout': ('3.0', float),
        **{f.name: (str(getattr(defaults, f.name)), float) for f in fields(FlightOptions)},
    }
    # Example-specific defaults replace existing entries, avoiding duplicate arguments.
    options.update({name: (default, kind) for name, default, kind in extra_arguments})
    descriptions = {
        'command_mode': 'Command type for all phases: velocity PD or body-rate cascaded PID.',
        'share_tracking_controller': 'Share one tracking controller; keep history per drone name.',
        'tracking_duration': 'Seconds tracking the fixed point or complete path; excludes takeoff and landing.',
        'square_size': 'Side length of the square in metres.',
        'obstacle_names': 'Named /poses obstacles as a YAML list; swarm peers are always included.',
        'horizontal_radius': 'Maximum XY drift from the starting position during takeoff only (metres).',
    }
    arguments, parameters = [], {}
    for name, (default, kind) in options.items():
        arguments.append(DeclareLaunchArgument(
            name, default_value=default, description=descriptions.get(
                name, 'Fixed world [x, y, z] goal in metres.' if name.startswith('goals.') else ''),
            choices=['velocity', 'body_rate'] if name == 'command_mode' else None))
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=kind)
    arguments.extend([
        DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false'],
            description='Open RViz and publish swarm position markers.'),
        DeclareLaunchArgument(
            'rviz_config_file', default_value=str(share / 'rviz/swarm.rviz'),
            description='RViz display configuration file.'),
    ])
    return LaunchDescription(arguments + [
        Node(
            package='crazyflie_control', executable='swarm_visualization',
            condition=IfCondition(LaunchConfiguration('rviz')),
            parameters=[{
                name: parameters[name]
                for name in ('crazyflies_yaml_file', 'frame_id', 'state_timeout')
            }, {'position_source': 'state_estimate'}], output='screen'),
        Node(
            package='rviz2', executable='rviz2', name='swarm_rviz',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', LaunchConfiguration('rviz_config_file'),
                       '-f', LaunchConfiguration('frame_id')], output='screen'),
        Node(
            package='crazyflie_control', executable=executable, name=executable,
            parameters=[parameters], output='screen', emulate_tty=True,
            # Recovery requests every enabled drone, then confirms motor stops.
            sigterm_timeout='120', sigkill_timeout='10'),
    ])
