"""Time-based reference generators, independent of controllers and ROS."""

import math

import numpy as np

from .body_rate_control import Reference


def _fraction(t, duration):
    if not math.isfinite(t) or not math.isfinite(duration) or duration <= 0:
        raise ValueError('Trajectory time must be finite and duration must be positive')
    return min(max(t / duration, 0.0), 1.0)


def line_reference(t, start, end, duration, yaw_deg=0.0):
    """Linear position ramp, holding the endpoint after duration seconds."""
    fraction = _fraction(t, duration)
    start, end = (np.asarray(value, dtype=float).reshape(3) for value in (start, end))
    velocity = (end - start) / duration if 0 <= t < duration else np.zeros(3)
    return Reference(start + fraction * (end - start), velocity, yaw_deg=yaw_deg)


def circle_reference(t, start, radius, duration, yaw_deg=0.0):
    """One horizontal circle, starting/ending at start with zero speed/acceleration."""
    s = _fraction(t, duration)
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError('Circle radius must be finite and positive')
    start = np.asarray(start, dtype=float).reshape(3)
    # Quintic timing gives a smooth departure and stop at the same position.
    angle = 2 * math.pi * (10 * s**3 - 15 * s**4 + 6 * s**5)
    angular_speed = 2 * math.pi * (30 * s**2 - 60 * s**3 + 30 * s**4) / duration
    angular_acceleration = 2 * math.pi * (60 * s - 180 * s**2 + 120 * s**3) / duration**2
    radial = np.array([math.cos(angle), math.sin(angle), 0.0])
    tangent = np.array([-math.sin(angle), math.cos(angle), 0.0])
    return Reference(
        position=start + radius * (radial - [1, 0, 0]),
        velocity=radius * angular_speed * tangent,
        acceleration=radius * (angular_acceleration * tangent - angular_speed**2 * radial),
        yaw_deg=yaw_deg,
    )
