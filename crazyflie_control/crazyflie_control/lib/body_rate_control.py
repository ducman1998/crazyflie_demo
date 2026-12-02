"""Controller inputs/outputs and the default PID, independent of ROS."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
import math
from typing import TYPE_CHECKING

import numpy as np

from .cascaded_pid import CascadedPIDController, CascadedPIDParameters, PIDGains

if TYPE_CHECKING:
    from .flight_control import DroneState, TargetState


@dataclass(frozen=True)
class BodyRateCommand:
    """Standard body rates in deg/s and raw PWM thrust; axes x forward, y left, z up."""

    roll_rate_deg_s: float = 0.0
    pitch_rate_deg_s: float = 0.0
    yaw_rate_deg_s: float = 0.0
    thrust_pwm: float = 0.0


def default_pid_parameters(thrust_base: float, thrust_min: float = 20000.0) -> CascadedPIDParameters:
    """Shared CF2 gains/limits; keep the defaults for all PID examples in one place."""
    if not (math.isfinite(thrust_base) and math.isfinite(thrust_min)
            and 0 <= thrust_min < thrust_base <= 55000 and thrust_base >= 20000):
        raise ValueError('Invalid firmware thrustBase/thrustMin')
    return CascadedPIDParameters(
        position=(PIDGains(2.0, 0.0, 0.0), PIDGains(2.0, 0.0, 0.0),
                  PIDGains(2.0, 0.5, 0.0)),
        velocity=(PIDGains(25.0, 1.0, 0.0), PIDGains(25.0, 1.0, 0.0),
                  PIDGains(25.0, 15.0, 0.0)),
        attitude=(PIDGains(6.0, 3.0, 0.0, 20.0), PIDGains(6.0, 3.0, 0.0, 20.0),
                  PIDGains(6.0, 1.0, 0.35, 20.0)),
        thrust_base=thrust_base, thrust_min=thrust_min,
    )


class PIDController:
    """Cascaded PID using the same state/target inputs as the swarm controllers.

    State/target angles use radians. The existing PID uses position, linear
    velocity, and attitude with target position/yaw; the complete state and
    target remain available through this interface. Output is the legacy
    degree-based BodyRateCommand, converted to SI by BodyRatePIDController.
    """

    def __init__(self, thrust_base: float, thrust_min: float = 20000.0) -> None:
        self.parameters = default_pid_parameters(thrust_base, thrust_min)
        self._pid = CascadedPIDController(self.parameters)

    def reset(self) -> None:
        self._pid.reset()

    def copy_state_from(self, other: PIDController) -> None:
        """Carry PID history across flight phases without sharing mutable state."""
        if self.parameters != other.parameters:
            raise ValueError('PID state transfer requires matching gains and thrust parameters')
        self._pid = deepcopy(other._pid)

    def compute(self, state: DroneState, target: TargetState, dt: float) -> BodyRateCommand:
        # The inner PID uses degree angles and the firmware pitch convention.
        firmware_orientation = np.rad2deg(state.attitude_rpy) * [1, -1, 1]
        command = self._pid.update(target.position, state.position,
                                   state.velocity, firmware_orientation,
                                   math.degrees(target.yaw), dt)
        return BodyRateCommand(command.roll_rate_deg_s, -command.pitch_rate_deg_s,
                               command.yaw_rate_deg_s, command.thrust)
