"""Controller inputs/outputs and the default PID, independent of ROS."""

from copy import deepcopy
from dataclasses import dataclass, field
import math

import numpy as np

from .cascaded_pid import CascadedPIDController, CascadedPIDParameters, PIDGains


@dataclass(frozen=True)
class Reference:
    """Desired world position [m], velocity [m/s], acceleration [m/s²], yaw [deg]."""

    position: np.ndarray
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    acceleration: np.ndarray = field(default_factory=lambda: np.zeros(3))
    yaw_deg: float = 0.0

    def __post_init__(self):
        for name in ('position', 'velocity', 'acceleration'):
            value = np.asarray(getattr(self, name), dtype=float)
            if value.shape != (3,) or not np.isfinite(value).all():
                raise ValueError(f'Reference.{name} must contain three finite values')
            object.__setattr__(self, name, value.copy())
        if not math.isfinite(self.yaw_deg):
            raise ValueError('Reference.yaw_deg must be finite')


@dataclass(frozen=True)
class BodyRateCommand:
    """Standard body rates in deg/s and raw PWM thrust; axes x forward, y left, z up."""

    roll_rate_deg_s: float = 0.0
    pitch_rate_deg_s: float = 0.0
    yaw_rate_deg_s: float = 0.0
    thrust_pwm: float = 0.0


def default_pid_parameters(thrust_base, thrust_min=20000.0):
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
    """Default CF2 gains, with a standard body-frame compute() interface.

    This PID uses reference position/yaw. Reference velocity/acceleration and
    measured angular velocity are available to replacement controllers.
    """

    def __init__(self, thrust_base, thrust_min=20000.0):
        self.parameters = default_pid_parameters(thrust_base, thrust_min)
        self._pid = CascadedPIDController(self.parameters)

    def reset(self):
        self._pid.reset()

    def copy_state_from(self, other):
        """Carry PID history across flight phases without sharing mutable state."""
        if self.parameters != other.parameters:
            raise ValueError('PID state transfer requires matching gains and thrust parameters')
        self._pid = deepcopy(other._pid)

    def compute(self, current_position, current_orientation, current_linear_velocity,
                current_angular_velocity, reference, dt):
        # The original PID uses firmware pitch coordinates internally.
        firmware_orientation = np.asarray(current_orientation) * [1, -1, 1]
        command = self._pid.update(reference.position, current_position,
                                   current_linear_velocity, firmware_orientation,
                                   reference.yaw_deg, dt)
        return BodyRateCommand(command.roll_rate_deg_s, -command.pitch_rate_deg_s,
                               command.yaw_rate_deg_s, command.thrust)
