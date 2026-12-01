"""Take off, rotate the formation around its measured center, then land in place."""

import math
import time

import numpy as np

from .swarm_takeoff_land import SwarmTakeoffLand, main as run_mission


def rotation_progress(elapsed, duration, ramp_duration):
    """Steady rotation between cosine speed ramps; return progress and speed."""
    t = float(np.clip(elapsed, 0.0, duration))
    ramp = min(ramp_duration, duration / 2)
    speed = 1 / (duration - ramp)

    def start(time_in_ramp):
        angle = math.pi * time_in_ramp / ramp
        return (0.5 * speed * (time_in_ramp - ramp * math.sin(angle) / math.pi),
                0.5 * speed * (1 - math.cos(angle)))

    if t < ramp:
        return start(t)
    if t > duration - ramp:
        remaining, rate = start(duration - t)
        return 1 - remaining, rate
    return speed * (t - ramp / 2), speed


class SwarmRotateLand(SwarmTakeoffLand):
    def __init__(self):
        self.orbit = None
        self.landing_in_place = False
        super().__init__(use_mocap=False)
        self.rotation_rounds = self.declare_parameter('rotation_rounds', 2).value
        if type(self.rotation_rounds) is not int or self.rotation_rounds < 1:
            raise ValueError('rotation_rounds must be a positive integer')
        for name, default in (('rotation_period', 5.0), ('rotation_ramp_duration', 1.0),
                              ('max_rotation_acceleration', 3.0)):
            value = float(self.declare_parameter(name, default).value)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
            setattr(self, name, value)
        self.rotation_duration = float(self.declare_parameter('rotation_duration', 0.0).value)
        if not math.isfinite(self.rotation_duration) or self.rotation_duration < 0:
            raise ValueError('rotation_duration must be finite and nonnegative (0 uses rotation_period)')
        if len(self.drones) < 2:
            raise ValueError('Swarm rotation requires at least two enabled drones')
        self.get_logger().info(
            f'Rotation mission: {self.rotation_rounds} counterclockwise turns around the '
            'measured airborne center; land at each drone\'s final XY position')

    def horizontal_reference(self, drone, now):
        name = drone.spec.name
        if self.orbit is not None:
            started, duration, center, offsets = self.orbit
            progress, rate = rotation_progress(
                now - started, duration, self.rotation_ramp_duration)
            angle = 2 * math.pi * self.rotation_rounds * progress
            angular_speed = 2 * math.pi * self.rotation_rounds * rate
            c, s = math.cos(angle), math.sin(angle)
            offset = np.array([[c, -s], [s, c]]) @ offsets[name]
            return center + offset, angular_speed * np.array([-offset[1], offset[0]])
        return super().horizontal_reference(drone, now)

    def horizontal_monitor_center(self, drone):
        if self.orbit is not None:
            return self.horizontal_reference(drone, time.monotonic())[0]
        if self.landing_in_place:
            return np.asarray(drone.hold_xy)
        return super().horizontal_monitor_center(drone)

    def after_takeoff(self):
        # Parent run() calls this only after the complete swarm settles at height.
        self.wait(self.hover_duration)
        positions = {drone.spec.name: self.sensors(drone)[1][:2].copy()
                     for drone in self.drones}
        center = np.mean(list(positions.values()), axis=0)
        offsets = {name: position - center for name, position in positions.items()}
        radius = max(float(np.linalg.norm(offset)) for offset in offsets.values())
        angle = 2 * math.pi * self.rotation_rounds
        duration = max(self.rotation_duration or self.rotation_rounds * self.rotation_period,
                       2 * self.rotation_ramp_duration)
        if radius > 1e-9:
            # Reserve 20% of command speed for position feedback. Bound the
            # combined tangential/centripetal acceleration at the outer radius.
            speed_limit = 0.8 * self.max_horizontal_speed / radius
            k = math.pi / (2 * self.rotation_ramp_duration)
            a = self.max_rotation_acceleration / radius
            acceleration_limit = math.sqrt(2 * a * a / (math.sqrt(k ** 4 + 4 * a * a) + k * k))
            angular_speed = min(speed_limit, acceleration_limit)
            duration = max(duration, angle / angular_speed + self.rotation_ramp_duration)
        self.get_logger().info(
            f'Swarm center XY=({center[0]:.3f}, {center[1]:.3f}) m, '
            f'outer radius={radius:.3f} m; rotating {self.rotation_rounds} turns in '
            f'{duration:.1f} s ({duration / self.rotation_rounds:.1f} s/round average) '
            f'at assigned z={min(d.flight_height for d in self.drones):.3f}..'
            f'{max(d.flight_height for d in self.drones):.3f} m; '
            f'XY speed limit={self.max_horizontal_speed:.2f} m/s')
        self.orbit = (time.monotonic(), duration, center, offsets)
        for drone in self.drones:
            drone.phase = 'rotating'
        self.wait(duration)
        # Start descent at the actual final positions, without a return profile
        # or waiting for precise alignment with the original takeoff positions.
        landing_positions = {drone.spec.name: self.sensors(drone)[1][:2].copy()
                             for drone in self.drones}
        for drone in self.drones:
            drone.hold_xy = tuple(float(value) for value in landing_positions[drone.spec.name])
        self.orbit = None
        self.landing_in_place = True
        self.get_logger().info('Rotation complete; landing immediately at current XY positions')
        # Parent run() now calls land_all() immediately, with these XY hold targets.


def main(args=None):
    run_mission(args=args, node_type=SwarmRotateLand)
