"""Take off, fly one square in the world XY plane, then land at the final position.

Run with: ros2 run crazyflie_control swarm_velocity_control
After readiness checks, enabled drones climb 0.5 m, then follow identical square
offsets from their own takeoff targets: +X, +Y, -X, -Y. The reference returns to
the starting point, holds altitude and yaw, and comes to rest at every corner.
This preserves the drones' relative formation. The server and state estimation
must already be running; the mission begins without keyboard confirmation.

Set ROS parameters with --ros-args -p name:=value. square_size is the side length
in meters (node default 0.2); tracking_duration is the time for the whole square
in seconds (default 5), with one quarter per edge. takeoff_height is meters above
ground (default 0.5). command_mode defaults to velocity; body_rate uses the default
cascaded PID and requires the C++ backend. control_rate_hz defaults to 20 Hz.
crazyflies_yaml_file must match the server's enabled inventory.
share_tracking_controller=true reuses one tracker across drones; change
create_tracking_controller() to plug in a custom tracker for the square phase.
The matching launch file instead defaults to a 0.5 m square over 12 s.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from rclpy.parameter import Parameter

from .lib.drone_interface import DroneInterface
from .lib.flight_control import (
    CommandMode, Controller, DroneState, TargetState, VelocityPDController, smooth_line,
)
from .lib.swarm_flight import FlightOptions, SwarmFlightBase, run_flight


class SwarmVelocityControl(SwarmFlightBase):
    def __init__(
        self, *, command_mode: CommandMode = 'velocity',
        share_tracking_controller: bool = False,  # True: one tracker with history keyed by drone name
        options: FlightOptions | None = None,
        crazyflies_yaml_file: str | Path | None = None,
        node_name: str = 'swarm_velocity_control',
        parameter_overrides: list[Parameter] | None = None,
        square_size: float = 0.2,
    ) -> None:
        super().__init__(
            command_mode=command_mode, share_tracking_controller=share_tracking_controller,
            options=options, crazyflies_yaml_file=crazyflies_yaml_file,
            node_name=node_name, parameter_overrides=parameter_overrides)
        # Side length of each drone's square, metres.
        self.square_size = float(self.declare_parameter('square_size', square_size).value)

    def create_tracking_controller(self, drone: DroneInterface) -> Controller:
        """Example: plug an existing controller into the base's tracking hook."""
        if self.command_mode == 'velocity':
            # Replace this with MyLearnedController(...) to customize tracking.
            # share_tracking_controller=True loads one instance for the swarm;
            # keep any history in a dict keyed by state.drone_name.
            # compute(state, target, dt) returns VelocityCommand. Takeoff/landing use the base PD.
            return VelocityPDController(kp=(2.0, 2.0, 3.0), kd=(0.25, 0.25, 0.25))
        # Body-rate mode reuses the base's cascaded PID.
        return super().create_tracking_controller(drone)

    def trajectory(self, t: float, states: dict[str, DroneState]) -> dict[str, TargetState]:
        edge_duration = self.options.tracking_duration / 4  # seconds per edge
        edge = min(int(max(t, 0.0) / edge_duration), 3)  # edge index 0..3
        size = self.square_size
        # World XYZ offsets; the last corner closes the square.
        corners = np.array([[0, 0, 0], [size, 0, 0], [size, size, 0], [0, size, 0], [0, 0, 0]])
        return {name: smooth_line(
            t - edge * edge_duration,
            TargetState(start.position + corners[edge], attitude_rpy=start.attitude_rpy),
            TargetState(start.position + corners[edge + 1], attitude_rpy=start.attitude_rpy),
            edge_duration) for name, start in self.tracking_start.items()}


def main(args: list[str] | None = None) -> None:
    run_flight(SwarmVelocityControl, args)
