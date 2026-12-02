"""Take off, move toward fixed XYZ goals while filtering XY motion, then land.

Prefer: ros2 launch crazyflie_control swarm_cbf_velocity_control.launch.py
Each drone first climbs above its own measured ground, then tracks its absolute
world-frame goal while holding takeoff yaw. A control barrier function (CBF)
adjusts horizontal velocity to enforce planar separation constraints from other
drones and named obstacles. Vertical velocity and yaw commands pass through.
Tracking ends after tracking_duration even if a goal has not been reached;
drones then descend at their current XY positions and disarm.

Set goals.<drone_name> to [x, y, z] in world meters for EVERY enabled drone.
There are no node-level default goals; the launch file supplies example goals.
crazyflies_yaml_file and frame_id must match the running server and estimator.
Only command_mode=velocity is accepted. obstacle_names lists external objects
on /poses (default box1, box2, box3); an empty list uses swarm peers only.
cbf_distance is planar center-to-center separation in meters; cbf_alpha controls
approach/escape response; max_horizontal_speed limits XY speed in m/s.
obstacle_timeout (default 2 s) limits the age of a complete obstacle map. Missing
obstacles prevent arming. If data later becomes stale, nominal XY motion stops,
but CBF escape corrections can still move a drone away from known obstacles.
The server and pose publisher must already be running before this mission.
"""

from __future__ import annotations

import math
from pathlib import Path
import time
from typing import cast

import numpy as np
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from .lib.cbf import ALPHA, D_OBS, VelocityCBFFilter
from .lib.drone_interface import DroneInterface
from .lib.flight_control import (
    BodyRateCommand, CommandMode, Controller, DroneState, TargetState,
    VelocityCommand, VelocityPDController, vector,
)
from .lib.state_estimate import message_is_fresh
from .lib.swarm_flight import FlightOptions, SwarmFlightBase, run_flight


class SwarmCBFVelocityControl(SwarmFlightBase):
    def __init__(
        self, *, command_mode: CommandMode = 'velocity',
        share_tracking_controller: bool = False,
        options: FlightOptions | None = None,
        crazyflies_yaml_file: str | Path | None = None,
        node_name: str = 'swarm_cbf_velocity_control',
        parameter_overrides: list[Parameter] | None = None,
        goals: dict[str, list[float]] | None = None,
        obstacle_names: list[str] | None = None,
        obstacle_timeout: float = 2.0,
        cbf_distance: float = D_OBS,
        cbf_alpha: float = ALPHA,
    ) -> None:
        super().__init__(
            command_mode=command_mode, share_tracking_controller=share_tracking_controller,
            options=options, crazyflies_yaml_file=crazyflies_yaml_file, node_name=node_name,
            parameter_overrides=parameter_overrides)
        if self.command_mode != 'velocity':
            raise ValueError('SwarmCBFVelocityControl requires command_mode=velocity')
        # Required fixed world XYZ goals (m), supplied in the launch file or Python.
        self.goals: dict[str, np.ndarray] = {}
        goals = goals or {}
        for name in self.drones:
            default = ([float(v) for v in goals[name]] if name in goals
                       else Parameter.Type.DOUBLE_ARRAY)
            self.goals[name] = vector(self.declare_parameter(f'goals.{name}', default).value)
        names = self.declare_parameter(
            'obstacle_names', ['box1', 'box2', 'box3'] if obstacle_names is None else obstacle_names,
            descriptor=ParameterDescriptor(dynamic_typing=True)).value
        # Peers always use current state estimates.
        self.obstacle_names: set[str] = set(names) - self.drones.keys()
        self.obstacle_timeout = float(self.declare_parameter('obstacle_timeout', obstacle_timeout).value)
        if not math.isfinite(self.obstacle_timeout) or self.obstacle_timeout <= 0:
            raise ValueError('Obstacle timeout must be finite and positive')
        self.obstacle_positions: dict[str, np.ndarray] = {}  # world XY, metres
        self._obstacle_received_at: float | None = None  # last complete, valid frame
        # Always one CBF instance, independent of nominal-controller sharing.
        self.cbf = VelocityCBFFilter(
            d_obs=float(self.declare_parameter('cbf_distance', cbf_distance).value),
            alpha=float(self.declare_parameter('cbf_alpha', cbf_alpha).value),
            max_speed=self.options.max_horizontal_speed)
        self._poses_subscription = self.create_subscription(
            NamedPoseArray, '/poses', self._update_obstacles, qos_profile_sensor_data)

    def create_tracking_controller(self, drone: DroneInterface) -> Controller:
        # This PD is used only during tracking; takeoff/landing keep the base defaults.
        return VelocityPDController(kp=(2.0, 2.0, 3.0), kd=(0.25, 0.25, 0.25))

    def trajectory(self, t: float, states: dict[str, DroneState]) -> dict[str, TargetState]:
        # Constant position targets; preserve each drone's takeoff yaw.
        return {name: self._hold(position, self.tracking_start[name].yaw)
                for name, position in self.goals.items()}

    def _update_obstacles(self, message: NamedPoseArray) -> None:
        if (message.header.frame_id != self.frame_id
                or not message_is_fresh(self, message, self.obstacle_timeout)):
            return
        positions = {}
        for named in message.poses:
            if named.name in self.obstacle_names:
                point = named.pose.position
                xy = np.array([point.x, point.y], dtype=float)
                if np.isfinite(xy).all():
                    positions[named.name] = xy
        if positions.keys() != self.obstacle_names:
            return  # Keep the last complete map through brief marker occlusions.
        self.obstacle_positions, self._obstacle_received_at = positions, time.monotonic()

    def _obstacles_fresh(self) -> bool:
        return not self.obstacle_names or (
            self._obstacle_received_at is not None
            and time.monotonic() - self._obstacle_received_at <= self.obstacle_timeout)

    def check(self) -> None:
        super().check()
        self._wait_until(self._obstacles_fresh, self.PREFLIGHT_TIMEOUT, 'CBF obstacle poses')

    def filter_commands(
        self, states: dict[str, DroneState], commands: dict[str, VelocityCommand | BodyRateCommand],
    ) -> dict[str, VelocityCommand | BodyRateCommand]:
        filtered: dict[str, VelocityCommand | BodyRateCommand] = {}
        fresh = self._obstacles_fresh()
        for name, command in commands.items():
            command = cast(VelocityCommand, command)  # Base already validated velocity mode.
            obstacles = np.asarray([
                *self.obstacle_positions.values(),
                *(state.position[:2] for other, state in states.items() if other != name),
            ], dtype=float).reshape(-1, 2)
            # Stale external data stops XY progress; CBF escape corrections still apply.
            desired_xy = command.velocity[:2] if fresh else np.zeros(2)
            velocity_xy = self.cbf.compute(states[name].position[:2], desired_xy, obstacles)
            filtered[name] = VelocityCommand(
                [*velocity_xy, command.velocity[2]], yaw_rate=command.yaw_rate)
        return filtered


def main(args: list[str] | None = None) -> None:
    run_flight(SwarmCBFVelocityControl, args)
