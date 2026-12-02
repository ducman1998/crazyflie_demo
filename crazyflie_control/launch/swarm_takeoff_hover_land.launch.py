"""Launch a vertical takeoff, 3-second hover, and landing for enabled drones.

Run: ros2 launch crazyflie_control swarm_takeoff_hover_land.launch.py
Once telemetry and firmware are ready, drones automatically arm, climb 0.5 m
above their measured ground over 3 s, hold their takeoff positions/yaw for 3 s,
then descend and disarm. The descent reference lasts 3 s; touchdown confirmation
may extend it. Start the server and state estimation separately first.
RViz opens alongside the mission and displays the enabled drones' positions and IDs.

Override settings with name:=value after the command:
- crazyflies_yaml_file: use the same enabled inventory as the server.
- takeoff_height:=0.5: height above each drone's ground, in meters.
- tracking_duration:=3.0: hover time, in seconds; excludes ascent/descent.
- takeoff_duration:=3.0 / land_duration:=3.0: reference durations, in seconds.
- command_mode:=velocity: or body_rate, which requires the C++ backend.
- control_rate_hz:=20.0: command frequency, allowed range 20..100 Hz.
- frame_id:=mocap: world frame used by the estimator.
- rviz:=false: skip RViz and its marker publisher (default true).
- rviz_config_file: path to a display configuration (default rviz/swarm.rviz).
"""

from launch import LaunchDescription

from crazyflie_control.lib.flight_launch import flight_launch


def generate_launch_description() -> LaunchDescription:
    return flight_launch(
        "swarm_takeoff_hover_land",
        extra_arguments=(
            # Select velocity or body-rate mode for the flight.
            ("command_mode", "velocity", str),
            # Control update frequency (Hz) for the selected controller.
            ('control_rate_hz', '20.0', float),
            # Seconds tracking a constant point after takeoff; excludes landing.
            # In this demo, tracking duration is also the hovering time, since the 
            # reference is constant. The drone will hover for this duration before landing.
            ("tracking_duration", "3.0", float),
        ),
    )
