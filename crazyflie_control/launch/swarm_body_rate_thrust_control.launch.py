"""Launch the same square flight for every drone using body-rate/thrust commands.

Run: ros2 launch crazyflie_control swarm_body_rate_thrust_control.launch.py
Enabled drones climb 0.5 m, then all fly a 1.0 m square along world XY axes.
Each drone follows the same timed offsets from its own starting position. Paths
start at measured tracking-entry positions, hold height/yaw, and finish back at
their starts after 10 s before landing. The C++ server and estimator must already
be running; arming begins automatically after readiness checks.
RViz opens alongside the mission and displays the enabled drones' positions and IDs.

Override settings with name:=value:
- square_size:=1.0: square side length in meters for every drone.
- tracking_duration:=10.0: seconds for one complete path, excluding ascent/descent.
- takeoff_height:=0.5: meters above measured ground.
- control_rate_hz:=50.0: command frequency, 20..100 Hz.
- command_mode:=body_rate: sends body rates and raw thrust; velocity is also accepted.
- share_tracking_controller:=true: share the tracker with history per drone name.
- crazyflies_yaml_file: inventory matching the server.
- rviz:=false: skip RViz and its marker publisher (default true).
- rviz_config_file: path to a display configuration (default rviz/swarm.rviz).
"""

from launch import LaunchDescription

from crazyflie_control.lib.flight_launch import flight_launch


def generate_launch_description() -> LaunchDescription:
    return flight_launch(
        'swarm_body_rate_thrust_control',
        extra_arguments=(
            # Body angular rates (rad/s internally) plus raw thrust PWM.
            ('command_mode', 'body_rate', str),
            # Body-rate control update frequency (Hz).
            ('control_rate_hz', '50.0', float),
            # true: one tracker with history per drone name; false: one per drone.
            ('share_tracking_controller', 'true', bool),
            # Square side length (m) for every drone.
            ('square_size', '1.0', float),
            # Seconds for one full square; excludes takeoff and landing.
            ('tracking_duration', '10.0', float),
        ),
    )
