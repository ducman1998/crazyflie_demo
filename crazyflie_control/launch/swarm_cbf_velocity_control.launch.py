"""Launch takeoff, fixed-goal velocity tracking with obstacle avoidance, and landing.

Run: ros2 launch crazyflie_control swarm_cbf_velocity_control.launch.py
Enabled drones automatically arm after readiness checks, climb 0.5 m above their
measured ground, then move toward the absolute world XYZ goals listed below.
A shared control barrier function (CBF) filters horizontal velocity for separation
from pipe2, pipe3, and other enabled drones. Each drone keeps its takeoff yaw.
After 30 s of tracking, drones land at their current XY positions even if a goal
has not been reached. Start the server and /poses publisher separately first.
RViz opens by default and displays drone positions and IDs.

Set a goal in world meters for every enabled drone. Override settings with name:=value:
- crazyflies_yaml_file / frame_id: match the server inventory and estimator frame.
- goals.cf1 / goals.cf6: absolute [x, y, z] targets; Z must fit the flight bounds.
- tracking_duration:=30.0: seconds moving toward/holding goals before landing.
- max_horizontal_speed:=1.0: horizontal command speed limit in m/s.
- obstacle_names: external /poses names, default [pipe2, pipe3]; '[]' uses peers only.
- obstacle_timeout:=2.0: maximum complete obstacle-map age, in seconds.
- cbf_distance:=0.35: planar center-to-center separation in meters.
- cbf_alpha:=0.25: barrier approach/escape gain, in 1/s.
- share_tracking_controller:=true: share the nominal PD; the CBF is always shared.
- rviz:=false: skip RViz and its marker publisher; rviz_config_file selects the display.
Only velocity command mode is supported. External obstacles update on every valid
/poses message; peers use current estimated positions on each control update.
Missing obstacle poses prevent arming. Stale data stops nominal XY progress,
while separation corrections can still move a drone away from known obstacles.
"""

from typing import List

from launch import LaunchDescription

from crazyflie_control.lib.flight_launch import flight_launch


def generate_launch_description() -> LaunchDescription:
    # Absolute world [x, y, z] goals (m). List a goal for every enabled drone.
    # Keep goal entries aligned with the enabled drones in crazyflies_yaml_file.
    goals: dict[str, list[float]] = {
        'cf1': [3.6, -1.0, 0.5],
        # 'cf2': [0.6, 0.3, 0.5],
        # 'cf3': [1.2, 0.3, 0.5],
        # 'cf4': [1.8, 0.3, 0.5],
        # 'cf5': [2.4, 0.3, 0.5],
        'cf6': [3.0, 0.0, 0.5],
        # 'cf7': [0.6, -0.3, 0.5],
        # 'cf8': [1.2, -0.3, 0.5],
        # 'cf9': [1.8, -0.3, 0.5],
        # 'cf10': [2.4, -0.3, 0.5],
        # 'cf11': [0.0, -0.9, 0.5],
        # 'cf12': [0.6, -0.9, 0.5],
        # 'cf13': [1.2, -0.9, 0.5],
        # 'cf14': [1.8, -0.9, 0.5],
        # 'cf15': [2.4, -0.9, 0.5],
        # 'cf16': [0.0, -1.5, 0.5],
        # 'cf17': [0.6, -1.5, 0.5],
        # 'cf18': [1.2, -1.5, 0.5],
        # 'cf19': [1.8, -1.5, 0.5],
        # 'cf20': [2.4, -1.5, 0.5],
    }
    return flight_launch(
        'swarm_cbf_velocity_control',
        extra_arguments=(
            *((f'goals.{name}', str(position), List[float]) for name, position in goals.items()),
            ('command_mode', 'velocity', str),
            # Control update frequency (Hz) for the selected controller.
            ('control_rate_hz', '20.0', float),
            # Nominal PD sharing only: the CBF is always shared by the swarm.
            ('share_tracking_controller', 'true', bool),
            # Seconds to reach and hold the fixed goals; excludes takeoff and landing.
            ('tracking_duration', '30.0', float),
            # Horizontal speed limit (m/s), applied inside the CBF optimization.
            ('max_horizontal_speed', '1.0', float),
            # External names updated on each valid /poses message; peers update every control tick.
            ('obstacle_names', '[pipe2, pipe3]', List[str]),
            # Maximum age of a complete external obstacle map (s).
            ('obstacle_timeout', '2.0', float),
            # Minimum planar centre-to-centre distance (m).
            ('cbf_distance', '0.35', float),
            # Barrier approach/escape gain (1/s).
            ('cbf_alpha', '0.25', float),
        ),
    )
