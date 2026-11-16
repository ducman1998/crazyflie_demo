"""World position -> velocity -> legacy attitude -> rates and raw thrust.

Pitch uses the firmware's inverted pitch convention throughout this module.
The ROS/server and firmware yaw sign conversions occur only in legacy_fields.
This is a hover controller adapted from the ROS 1 package, not a bit-exact
reimplementation of the firmware's filtered, body-aligned PID controller.
"""

from dataclasses import dataclass
import math

import numpy as np


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap_degrees(angle):
    return (angle + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class PIDGains:
    kp: float
    ki: float
    kd: float
    integral_limit: float = 1.0


class PID:
    """Bounded PID with conditional integration and no startup derivative kick."""

    def __init__(self, gains, low=-math.inf, high=math.inf, angular=False):
        self.gains, self.low, self.high, self.angular = gains, low, high, angular
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.previous_error = None

    def update_error(self, error, dt):
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(error):
            raise ValueError('PID error and positive dt must be finite')
        difference = 0.0 if self.previous_error is None else error - self.previous_error
        if self.angular:
            difference = wrap_degrees(difference)
        g = self.gains
        integral = clamp(self.integral + error * dt, -g.integral_limit, g.integral_limit)
        proportional_derivative = g.kp * error + g.kd * difference / dt
        raw = proportional_derivative + g.ki * integral
        if not ((raw > self.high and error > 0) or (raw < self.low and error < 0)):
            self.integral = integral
        self.previous_error = error
        return clamp(proportional_derivative + g.ki * self.integral, self.low, self.high)


@dataclass(frozen=True)
class CascadedPIDParameters:
    position: tuple
    velocity: tuple
    attitude: tuple
    thrust_base: float
    thrust_min: float
    thrust_max: float = 60000.0
    roll_pitch_limit_deg: float = 20.0
    xy_velocity_limit: float = 1.0
    z_velocity_limit: float = 0.5
    maximum_body_rate_deg_s: float = 180.0

    @staticmethod
    def required_names():
        return [
            group + '.' + axis + suffix + gain
            for group, axes, suffix in (
                ('posCtlPid', ('x', 'y', 'z'), 'K'),
                ('velCtlPid', ('vx', 'vy', 'vz'), 'K'),
                ('pid_attitude', ('roll', 'pitch', 'yaw'), '_k'),
            )
            for axis in axes for gain in ('p', 'i', 'd')
        ] + ['posCtlPid.thrustBase', 'posCtlPid.thrustMin']

    @classmethod
    def from_mapping(cls, values, **limits):
        if any(not math.isfinite(float(values[name])) for name in cls.required_names()):
            raise ValueError('Firmware gains and thrust parameters must be finite')
        def gains(group, axes, suffix, integral_limit):
            return tuple(PIDGains(*(float(values[f'{group}.{axis}{suffix}{g}'])
                                    for g in ('p', 'i', 'd')),
                                  integral_limit=integral_limit) for axis in axes)
        p = cls(
            position=gains('posCtlPid', ('x', 'y', 'z'), 'K', 1.0),
            velocity=gains('velCtlPid', ('vx', 'vy', 'vz'), 'K', 1.0),
            attitude=gains('pid_attitude', ('roll', 'pitch', 'yaw'), '_k', 20.0),
            thrust_base=float(values['posCtlPid.thrustBase']),
            thrust_min=float(values['posCtlPid.thrustMin']),
            **limits,
        )
        if not 0 <= p.thrust_min < p.thrust_base < p.thrust_max <= 60000:
            raise ValueError('Require 0 <= thrust_min < thrust_base < thrust_max <= 60000')
        if not 20000 <= p.thrust_base <= 55000:
            raise ValueError('Firmware thrustBase must be between 20000 and 55000')
        return p


@dataclass(frozen=True)
class ControlCommand:
    roll_rate_deg_s: float
    pitch_rate_deg_s: float
    yaw_rate_deg_s: float
    thrust: float
    desired_attitude_deg: np.ndarray


def legacy_fields(command, backend='cpp'):
    """Return Twist linear.x/y/z and angular.z for the selected server.

    Server: roll=linear.y, pitch=-linear.x, yaw=angular.z.
    cflib additionally negates pitch when packing its radio packet, unlike C++.
    Firmware RPYT decoder: yaw rate=-packet.yaw. Units: deg/s and raw PWM.
    """
    if backend not in ('cpp', 'cflib'):
        raise ValueError('backend must be cpp or cflib')
    pitch_field = -command.pitch_rate_deg_s if backend == 'cpp' else command.pitch_rate_deg_s
    return (pitch_field, command.roll_rate_deg_s,
            command.thrust, -command.yaw_rate_deg_s)


class CascadedPIDController:
    def __init__(self, parameters):
        self.parameters = p = parameters
        self.position_pids = tuple(
            PID(g, -limit, limit) for g, limit in zip(
                p.position, (p.xy_velocity_limit, p.xy_velocity_limit, p.z_velocity_limit)))
        self.velocity_pids = tuple(
            PID(g, -p.roll_pitch_limit_deg, p.roll_pitch_limit_deg)
            for g in p.velocity[:2]
        ) + (PID(p.velocity[2], (p.thrust_min - p.thrust_base) / 1000.0,
                 (p.thrust_max - p.thrust_base) / 1000.0),)
        self.attitude_pids = tuple(
            PID(g, -p.maximum_body_rate_deg_s, p.maximum_body_rate_deg_s, angular=True)
            for g in p.attitude)

    def reset(self):
        for pid in self.position_pids + self.velocity_pids + self.attitude_pids:
            pid.reset()

    def update(self, target_position, position, velocity, attitude_rpy_deg,
               target_yaw_deg, dt):
        target, position, velocity, attitude = (
            np.asarray(v, dtype=float).reshape(3)
            for v in (target_position, position, velocity, attitude_rpy_deg))
        if not all(np.isfinite(v).all() for v in (target, position, velocity, attitude)):
            raise ValueError('Controller input contains non-finite values')
        if not math.isfinite(target_yaw_deg):
            raise ValueError('Target yaw must be finite')
        desired_velocity = np.array([
            pid.update_error(e, dt) for pid, e in zip(self.position_pids, target - position)])
        vx, vy, vz = [pid.update_error(e, dt) for pid, e in zip(
            self.velocity_pids, desired_velocity - velocity)]
        yaw = math.radians(attitude[2])
        limit = self.parameters.roll_pitch_limit_deg
        desired = np.array([
            clamp(-vy * math.cos(yaw) + vx * math.sin(yaw), -limit, limit),
            clamp(-vx * math.cos(yaw) - vy * math.sin(yaw), -limit, limit),
            wrap_degrees(target_yaw_deg),
        ])
        rates = [pid.update_error(wrap_degrees(e), dt)
                 for pid, e in zip(self.attitude_pids, desired - attitude)]
        return ControlCommand(*rates, self.parameters.thrust_base + 1000 * vz, desired)
