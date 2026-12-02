"""Compute commands that move a drone toward a position and yaw target.

This library does not start ROS or fly drones by itself. A flight loop supplies
a DroneState, a TargetState, and dt (seconds) to controller.compute(), then sends
the returned command to the drone. VelocityPDController returns world velocity
and yaw rate. BodyRatePIDController returns body angular rates and raw thrust.
smooth_line() generates motion between two positions, with zero reference speed
and acceleration at both ends; it does not wait or publish commands.

For velocity control, kp, kd, and yaw_kp set the tracking gains. For body-rate
control, thrust_base and thrust_min come from the drone's firmware calibration;
a shared controller keeps separate PID history for each state.drone_name.
Positions are meters, linear velocities m/s, and angles/angular rates radians
and rad/s. Body axes are x forward, y left, z up; wire conversion happens in
DroneInterface.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import math
from typing import Literal

import numpy as np
from numpy.typing import ArrayLike

from .body_rate_control import PIDController, default_pid_parameters


CommandMode = Literal['velocity', 'body_rate']


def vector(value: ArrayLike, size: int = 3) -> np.ndarray:
    """Copy a finite vector so a controller cannot modify another drone's data."""
    result = np.array(value, dtype=float, copy=True)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f'Expected {size} finite values')
    result.setflags(write=False)
    return result


def wrap_angle(angle: float | np.ndarray) -> float | np.ndarray:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def quaternion(rpy: ArrayLike) -> np.ndarray:
    """Standard roll/pitch/yaw -> quaternion [x, y, z, w]."""
    r, p, y = np.asarray(rpy) / 2
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    return vector([sr * cp * cy - cr * sp * sy,
                   cr * sp * cy + sr * cp * sy,
                   cr * cp * sy - sr * sp * cy,
                   cr * cp * cy + sr * sp * sy], 4)


@dataclass(frozen=True)
class DroneState:
    position: np.ndarray  # world XYZ, m
    velocity: np.ndarray  # world XYZ, m/s
    attitude_rpy: np.ndarray  # standard roll/pitch/yaw, rad
    received_at: float  # host monotonic receive time, s
    frame_id: str = ''  # world reference frame name
    angular_velocity: np.ndarray | None = None  # body p/q/r, rad/s
    angular_velocity_source: str | None = None  # e.g. 'attitude_difference'
    angular_velocity_received_at: float | None = None  # host monotonic time, s
    drone_name: str = ''  # stable identity for per-drone controller history

    def __post_init__(self) -> None:
        for name in ('position', 'velocity', 'attitude_rpy'):
            object.__setattr__(self, name, vector(getattr(self, name)))
        if self.angular_velocity is not None:
            object.__setattr__(self, 'angular_velocity', vector(self.angular_velocity))

    @property
    def attitude(self) -> np.ndarray:
        return quaternion(self.attitude_rpy)


@dataclass(frozen=True)
class TargetState:
    position: np.ndarray  # desired world XYZ, m
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # world m/s
    acceleration: np.ndarray = field(default_factory=lambda: np.zeros(3))  # world m/s^2
    attitude_rpy: np.ndarray = field(default_factory=lambda: np.zeros(3))  # RPY, rad
    angular_velocity: np.ndarray | None = None  # desired body p/q/r, rad/s

    def __post_init__(self) -> None:
        for name in ('position', 'velocity', 'acceleration', 'attitude_rpy'):
            object.__setattr__(self, name, vector(getattr(self, name)))
        if self.angular_velocity is not None:
            object.__setattr__(self, 'angular_velocity', vector(self.angular_velocity))

    @property
    def attitude(self) -> np.ndarray:
        return quaternion(self.attitude_rpy)

    @property
    def yaw(self) -> float:
        return float(self.attitude_rpy[2])


@dataclass(frozen=True)
class VelocityCommand:
    velocity: np.ndarray  # world XYZ velocity, m/s
    yaw_rate: float = 0.0  # yaw rate, rad/s

    def __post_init__(self) -> None:
        object.__setattr__(self, 'velocity', vector(self.velocity))


@dataclass(frozen=True)
class BodyRateCommand:
    angular_velocity: np.ndarray  # body p/q/r, rad/s
    thrust_pwm: float  # raw firmware thrust, 0..60000

    def __post_init__(self) -> None:
        object.__setattr__(self, 'angular_velocity', vector(self.angular_velocity))


class Controller(ABC):
    """Shared controllers keep any per-drone history keyed by state.drone_name."""

    command_mode: CommandMode | None = None
    # These inputs must exist before arming and during control.
    required_state_fields: tuple[str, ...] = ('position', 'velocity', 'attitude_rpy')

    @abstractmethod
    def compute(
        self, state: DroneState, target: TargetState, dt: float,
    ) -> VelocityCommand | BodyRateCommand:
        """Return a command matching command_mode; do not perform ROS I/O."""

    def reset(self) -> None:
        """Called once before arming, not at each phase transition."""


class VelocityPDController(Controller):
    command_mode: CommandMode = 'velocity'

    def __init__(
        self, kp: ArrayLike = (2.0, 2.0, 3.0), kd: ArrayLike = (0.25, 0.25, 0.25),
        yaw_kp: float = 2.5,
    ) -> None:
        # kp [1/s], kd [unitless], yaw_kp [1/s].
        self.kp, self.kd, self.yaw_kp = vector(kp), vector(kd), float(yaw_kp)

    def compute(self, state: DroneState, target: TargetState, dt: float) -> VelocityCommand:
        velocity = (target.velocity + self.kp * (target.position - state.position)
                    + self.kd * (target.velocity - state.velocity))
        yaw_feedforward = 0.0 if target.angular_velocity is None else target.angular_velocity[2]
        return VelocityCommand(
            velocity, yaw_feedforward + self.yaw_kp * wrap_angle(target.yaw - state.attitude_rpy[2]))


class BodyRatePIDController(Controller):
    """Adapt the existing cascaded PID to the common SI input/output contract.

    This default PID uses position, linear velocity, and attitude with target
    position/yaw. Custom controllers also receive target derivatives, full
    attitude, and the available body angular velocity through the same API.
    """

    command_mode: CommandMode = 'body_rate'

    def __init__(self, thrust_base: float, thrust_min: float) -> None:
        self.parameters = default_pid_parameters(thrust_base, thrust_min)
        # Each lightweight PID context owns its integrals, errors, and calibration.
        self.history: dict[str, PIDController] = {}

    def configure_drone(self, drone_name: str, thrust_base: float, thrust_min: float) -> None:
        """Prepare this drone's PID context before flight."""
        self.history[drone_name] = PIDController(thrust_base, thrust_min)

    def reset(self) -> None:
        for pid in self.history.values():
            pid.reset()

    def compute(self, state: DroneState, target: TargetState, dt: float) -> BodyRateCommand:
        if state.drone_name not in self.history:
            self.configure_drone(
                state.drone_name, self.parameters.thrust_base, self.parameters.thrust_min)
        command = self.history[state.drone_name].compute(state, target, dt)
        return BodyRateCommand(np.deg2rad([
            command.roll_rate_deg_s, command.pitch_rate_deg_s, command.yaw_rate_deg_s]),
            command.thrust_pwm)


def smooth_line(t: float, start: TargetState, end: TargetState, duration: float) -> TargetState:
    """Quintic position reference with zero endpoint velocity/acceleration."""
    if not math.isfinite(duration) or duration <= 0 or not math.isfinite(t):
        raise ValueError('Reference time must be finite and duration must be positive')
    s = float(np.clip(t / duration, 0, 1))  # normalized progress, 0..1
    blend = 10 * s**3 - 15 * s**4 + 6 * s**5  # position interpolation weight
    speed = (30 * s**2 - 60 * s**3 + 30 * s**4) / duration  # blend rate, 1/s
    acceleration = (60 * s - 180 * s**2 + 120 * s**3) / duration**2  # blend acceleration, 1/s^2
    delta = end.position - start.position  # world displacement, m
    return TargetState(start.position + blend * delta, speed * delta,
                       acceleration * delta, end.attitude_rpy)


def body_rates(previous_rpy: np.ndarray, current_rpy: np.ndarray, dt: float) -> np.ndarray:
    """Finite-difference standard attitude into body rates, including yaw wrap."""
    roll, pitch, _ = current_rpy
    roll_dot, pitch_dot, yaw_dot = wrap_angle(current_rpy - previous_rpy) / dt
    return np.array([
        roll_dot - yaw_dot * math.sin(pitch),
        pitch_dot * math.cos(roll) + yaw_dot * math.sin(roll) * math.cos(pitch),
        -pitch_dot * math.sin(roll) + yaw_dot * math.cos(roll) * math.cos(pitch),
    ])
