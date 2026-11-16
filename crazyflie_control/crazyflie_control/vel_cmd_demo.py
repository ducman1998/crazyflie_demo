"""Reach world-frame waypoints with velocity PD control and turn at each one."""

import math
import time

import numpy as np

from .demo_common import FlightDemo, run_demo, wrap_angle


WAYPOINTS = [3.0, 0.0, 1.0, 3.0, -1.5, 1.5, 4.5, -0.75, 1.0,
             4.5, 0.75, 1.5, 3.0, 0.0, 1.0]


class VelocityCommandDemo(FlightDemo):
    def __init__(self):
        super().__init__('vel_cmd_demo')
        self.rate = self.positive_parameter('control_rate_hz', 20.0)
        self.max_speed = self.positive_parameter('max_speed', 1.0)
        self.max_yaw_rate = self.positive_parameter('max_yaw_rate_deg_s', 90.0)
        self.phase_timeout = self.positive_parameter('phase_timeout', 30.0)
        self.rotation_timeout = self.positive_parameter('rotation_timeout', 5.0)
        self.position_tolerance = self.positive_parameter('position_tolerance', 0.1)
        self.heading_change = float(self.declare_parameter('heading_change_deg', 90.0).value)
        waypoints = np.asarray(self.declare_parameter('waypoints', WAYPOINTS).value, dtype=float)
        if waypoints.size == 0 or waypoints.size % 3 or not np.isfinite(waypoints).all():
            raise ValueError('waypoints must contain finite XYZ triples in a flat list')
        if not math.isfinite(self.heading_change):
            raise ValueError('heading_change_deg must be finite')
        self.waypoints = waypoints.reshape(-1, 3)

    def move_to_waypoint(self, target):
        deadline = time.monotonic() + self.phase_timeout
        while time.monotonic() < deadline:
            self.check_running()
            state = self.state()
            error = target - state.position
            if np.linalg.norm(error) <= self.position_tolerance:
                self.velocity((0, 0, 0))
                return
            # Use logged estimator velocity, rather than differencing a stale pose.
            command = np.clip(np.array([1.5, 1.5, 2.5]) * error
                              - np.array([0.25, 0.25, 0.15]) * state.velocity,
                              -self.max_speed, self.max_speed)
            self.velocity(command)
            self.sleep(1 / self.rate)
        raise TimeoutError(f'{self.cf_name} did not reach waypoint {target}')

    def rotate(self):
        state = self.state()
        previous_yaw = math.radians(state.attitude_deg[2])
        previous_at = state.received_at
        target = wrap_angle(previous_yaw + math.radians(self.heading_change))
        measured_rate = 0.0
        deadline = time.monotonic() + self.rotation_timeout
        while time.monotonic() < deadline:
            self.check_running()
            state = self.state()
            yaw = math.radians(state.attitude_deg[2])
            error = wrap_angle(target - yaw)
            if abs(error) <= math.radians(5):
                self.velocity((0, 0, 0))
                return
            if state.received_at > previous_at:
                measured_rate = wrap_angle(yaw - previous_yaw) / (state.received_at - previous_at)
                previous_yaw, previous_at = yaw, state.received_at
            yaw_rate = float(np.clip(math.degrees(2 * error - 0.25 * measured_rate),
                                     -self.max_yaw_rate, self.max_yaw_rate))
            self.velocity((0, 0, 0), yaw_rate)
            self.sleep(1 / self.rate)
        raise TimeoutError(f'{self.cf_name} did not complete the heading change')

    def run(self):
        self.takeoff()
        for index, target in enumerate(self.waypoints, 1):
            self.get_logger().info(f'Waypoint {index}/{len(self.waypoints)}: {target}')
            self.move_to_waypoint(target)
            self.rotate()
        self.land()


def main(args=None):
    run_demo(VelocityCommandDemo, args)
