"""Take off, fly the same square relative to each drone's start, then land.

Run with: ros2 run crazyflie_control swarm_body_rate_thrust_control
After climbing, every drone traces one square along world +X, +Y, -X, -Y.
Each path is anchored once to the measured position and yaw at tracking entry,
holds altitude/yaw, and returns to its start before landing. All drones receive
the same timed position offsets, with reference speed zero at every corner.
The mission starts automatically when ready; the server and estimator must be
running. Default body-rate mode requires the C++ server backend.

Set ROS parameters with --ros-args -p name:=value. Node defaults: square_size=0.2 m,
tracking_duration=5 s for one complete square,
takeoff_height=0.5 m above ground, and control_rate_hz=50 Hz.
crazyflies_yaml_file selects enabled drones; the path does not depend on drone ID.
share_tracking_controller=true shares the tracker with separate per-drone PID
history; create_tracking_controller() is the hook for a custom tracking model.
Takeoff and landing use default controllers. The matching launch file overrides
square size to 1.0 m, tracking time to 10 s, and update rate to 50 Hz.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from rclpy.parameter import Parameter

from .lib.drone_interface import DroneInterface
from .lib.flight_control import (
    BodyRatePIDController, CommandMode, Controller, DroneState, TargetState, smooth_line,
)
from .lib.swarm_flight import FlightOptions, SwarmFlightBase, run_flight


class SwarmBodyRateThrustControl(SwarmFlightBase):
    def __init__(
        self, *, command_mode: CommandMode = 'body_rate',
        share_tracking_controller: bool = False,
        options: FlightOptions | None = None,
        crazyflies_yaml_file: str | Path | None = None,
        node_name: str = 'swarm_body_rate_thrust_control',
        parameter_overrides: list[Parameter] | None = None,
        square_size: float = 0.2,
    ) -> None:
        super().__init__(
            command_mode=command_mode, share_tracking_controller=share_tracking_controller,
            options=options or FlightOptions(control_rate_hz=50.0),
            crazyflies_yaml_file=crazyflies_yaml_file, node_name=node_name,
            parameter_overrides=parameter_overrides)
        # Square side length for every drone, metres.
        self.square_size = float(self.declare_parameter('square_size', square_size).value)
        # Measured position/yaw at tracking entry; keep these fixed during flight.
        self.path_start: dict[str, TargetState] = {}

    def create_tracking_controller(self, drone: DroneInterface) -> Controller:
        if self.command_mode == 'body_rate':
            # Replace this constructor with your body-rate learned controller.
            # Shared controllers keep history keyed by state.drone_name.
            # Takeoff and landing still use the base's default controllers.
            return BodyRatePIDController(drone.thrust_base, drone.thrust_min)
        return super().create_tracking_controller(drone)

    def track(self) -> None:
        self.path_start.clear()  # Capture new anchors if tracking is run again.
        super().track()

    def trajectory(self, t: float, states: dict[str, DroneState]) -> dict[str, TargetState]:
        targets: dict[str, TargetState] = {}
        for name, state in states.items():
            if name not in self.path_start:
                # states contains each drone's actual estimated position and yaw.
                # Capture once: using the moving position every tick would move the path.
                self.path_start[name] = TargetState(
                    state.position, attitude_rpy=[0, 0, state.attitude_rpy[2]])
            start = self.path_start[name]
            targets[name] = self._square_target(t, start)
        return targets

    def _square_target(self, t: float, start: TargetState) -> TargetState:
        edge_duration = self.options.tracking_duration / 4  # seconds per edge
        edge = min(int(max(t, 0.0) / edge_duration), 3)  # edge index 0..3
        size = self.square_size
        corners = np.array([[0, 0, 0], [size, 0, 0], [size, size, 0], [0, size, 0], [0, 0, 0]])
        return smooth_line(
            t - edge * edge_duration,
            TargetState(start.position + corners[edge], attitude_rpy=start.attitude_rpy),
            TargetState(start.position + corners[edge + 1], attitude_rpy=start.attitude_rpy),
            edge_duration)


def main(args: list[str] | None = None) -> None:
    run_flight(SwarmBodyRateThrustControl, args)
