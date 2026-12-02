"""Take off vertically, hover above each starting position, then land and disarm.

Run with: ros2 run crazyflie_control swarm_takeoff_hover_land
The mission starts automatically after readiness checks; it does not wait for
keyboard confirmation. With node defaults, every enabled drone climbs 0.5 m
above measured ground over 3 s, holds its position and yaw for 5 s, then follows
a 3 s descent reference. Landing can take longer while touchdown is confirmed.
The server and state estimation must already be running.

Set ROS parameters using --ros-args -p name:=value. Important settings:
- crazyflies_yaml_file: inventory matching the server; only enabled drones fly.
- takeoff_height: height above measured ground, in meters.
- tracking_duration: hover time, in seconds; excludes takeoff and landing.
- takeoff_duration / land_duration: ascent/descent reference times, in seconds.
- command_mode: velocity (default) or body_rate (requires the C++ backend).
- control_rate_hz: command update frequency, 20..100 Hz; default 20.
The matching launch file overrides hover time to 3 s.
"""

from .lib.flight_control import DroneState, TargetState
from .lib.swarm_flight import SwarmFlightBase, run_flight


class SwarmTakeoffHoverLand(SwarmFlightBase):
    def trajectory(self, t: float, states: dict[str, DroneState]) -> dict[str, TargetState]:
        return self.tracking_start  # constant takeoff targets, one per drone


def main(args: list[str] | None = None) -> None:
    run_flight(SwarmTakeoffHoverLand, args)
