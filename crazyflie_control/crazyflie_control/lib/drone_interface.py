"""Read telemetry and send flight commands for one drone.

This is a helper imported by swarm_flight, with no standalone flight command.
Each DroneInterface subscribes to one drone's estimated state and supervisor
feedback. snapshot() returns position, velocity, attitude, and estimated body
rates; publish() sends either world velocity or body rates plus thrust. The
flight loop calls these repeatedly to make the drone follow its target.

When constructing an interface, spec selects the drone name, command_mode selects
'velocity' or 'body_rate', and state_timeout is the maximum telemetry age in
seconds. The parent node's frame_id must match the estimator's world frame.
Controllers use meters and radians; this file converts angular commands to the
server's degree-based fields. publish() expects limits to be checked by the caller.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Optional

import numpy as np
from crazyflie_interfaces.msg import VelocityWorld
from crazyflie_interfaces.srv import Arm, Land, NotifySetpointsStop
from geometry_msgs.msg import Twist
from rclpy.publisher import Publisher

from .flight_control import (
    BodyRateCommand, CommandMode, Controller, DroneState, VelocityCommand,
)
from .state_estimate import StateEstimate, StateEstimateReader
from .supervisor import SupervisorReader

if TYPE_CHECKING:
    from .swarm_flight import SwarmFlightBase
    from .swarm_support import SwarmDrone


class DroneInterface:
    def __init__(
        self, node: SwarmFlightBase, spec: SwarmDrone,
        command_mode: CommandMode, state_timeout: float,
    ) -> None:
        self.node, self.spec, self.name = node, spec, spec.name
        self.command_mode, self.state_timeout = command_mode, state_timeout
        self.reader = StateEstimateReader(node, self.name, max_message_age=state_timeout)
        self.supervisor = SupervisorReader(node, self.name)
        self.clients = {
            name: node.create_client(kind, f'/{self.name}/{name}')
            for name, kind in (('arm', Arm), ('land', Land),
                               ('notify_setpoints_stop', NotifySetpointsStop))
        }
        self.velocity_publisher = node.create_publisher(
            VelocityWorld, f'/{self.name}/cmd_velocity_world', 1)
        self.rate_publisher = node.create_publisher(Twist, f'/{self.name}/cmd_vel_legacy', 1)
        self.default_controller: Controller | None = None  # takeoff and landing
        self.controller: Controller | None = None  # tracking; may be shared across drones
        self.ground_state: DroneState | None = None  # reference for heights and bounds
        # arm_requested: arming may need cleanup even if its reply was lost.
        # airborne: flight may be active until motor stop is confirmed.
        # stopping: send zero thrust instead of further tracking commands.
        self.arm_requested = self.airborne = self.stopping = False
        self.thrust_base: float | None = None  # nominal hover thrust from firmware
        self.thrust_min: float | None = None  # minimum active thrust for the PID
        # Saved firmware modes, restored after confirmed motor stop.
        self.original_parameters: dict[str, int | float] = {}
        self._previous: StateEstimate | None = None
        self._state: DroneState | None = None

    @property
    def command_publisher(self) -> Publisher:
        return self.velocity_publisher if self.command_mode == 'velocity' else self.rate_publisher

    def snapshot(self) -> Optional[DroneState]:
        sample = self.reader.snapshot(self.state_timeout)
        if self._previous is not None and sample.received_at == self._previous.received_at:
            return self._state
        # Convert the firmware pitch sign and degree angles to standard radians.
        rpy = np.deg2rad(sample.attitude_deg * [1, -1, 1])
        self._state = DroneState(
            sample.position, sample.velocity, rpy, sample.received_at, sample.frame_id,
            angular_velocity=sample.angular_velocity,
            angular_velocity_source='stateEstimateZ' if sample.angular_velocity is not None else None,
            angular_velocity_received_at=sample.received_at if sample.angular_velocity is not None else None,
            drone_name=self.name)
        self._previous = sample
        return self._state

    def publish(self, command: VelocityCommand | BodyRateCommand) -> None:
        """Publish a command already validated/limited by the base class."""
        if isinstance(command, BodyRateCommand):
            rates = np.rad2deg(command.angular_velocity)
            message = Twist()
            # Standard body axes -> C++ server legacy fields (degree rates).
            message.linear.x, message.linear.y = float(rates[1]), float(rates[0])
            message.linear.z, message.angular.z = float(command.thrust_pwm), -float(rates[2])
            self.rate_publisher.publish(message)
        else:
            message = VelocityWorld()
            message.header.stamp = self.node.get_clock().now().to_msg()
            message.header.frame_id = self.node.frame_id
            message.vel.x, message.vel.y, message.vel.z = map(float, command.velocity)
            # The local servers forward yaw_rate directly as firmware deg/s.
            message.yaw_rate = math.degrees(command.yaw_rate)
            self.velocity_publisher.publish(message)

    def zero_thrust(self) -> None:
        self.rate_publisher.publish(Twist())
