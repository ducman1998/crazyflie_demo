"""Launch a takeoff, one 0.5-meter square over 12 seconds, and landing.

Run: ros2 launch crazyflie_control swarm_velocity_control.launch.py
Every enabled drone climbs 0.5 m, flies the same +X, +Y, -X, -Y square relative
to its own takeoff target, then lands. Each edge takes 3 s; reference speed is
zero at corners. Altitude and yaw stay fixed during the square. Readiness checks
are followed by automatic arming; start the server and estimator separately.
RViz opens alongside the mission and displays the enabled drones' positions and IDs.

Override settings with name:=value:
- square_size:=0.5: side length in meters.
- tracking_duration:=12.0: seconds for all four edges, excluding takeoff/landing.
- takeoff_height:=0.5: meters above each measured ground.
- command_mode:=velocity: PD velocity control; body_rate requires the C++ backend.
- control_rate_hz:=20.0: command frequency, 20..100 Hz.
- share_tracking_controller:=true: one tracker shared across drones; false gives
  each drone a tracker. Takeoff and landing retain independent controllers.
- crazyflies_yaml_file: inventory matching the server; frame_id defaults to mocap.
- rviz:=false: skip RViz and its marker publisher (default true).
- rviz_config_file: path to a display configuration (default rviz/swarm.rviz).
"""

from launch import LaunchDescription

from crazyflie_control.lib.flight_launch import flight_launch


def generate_launch_description() -> LaunchDescription:
    return flight_launch(
        "swarm_velocity_control",
        extra_arguments=(
            # Square side length (m), relative to each drone's takeoff point.
            ("square_size", "0.5", float),
            # velocity: example tracking PD; body_rate: default cascaded PID.
            ("command_mode", "velocity", str),
            # Control update frequency (Hz) for the selected controller.
            ('control_rate_hz', '20.0', float),
            # true: one tracker with history per drone name; false: one instance per drone.
            ("share_tracking_controller", "true", bool),
            # Seconds for the complete four-edge square; excludes takeoff/landing.
            ("tracking_duration", "12.0", float),
        ),
    )
