"""Small example of extending BodyRateFlight with existing components.

- Override trajectory(t) to choose a trajectory generator returning Reference.
- Override create_tracking_controller() to choose a controller. This example
  reuses PIDController; return your own controller with compute() to replace it.
- Override move() only for extra logic per control step; the inherited method
  already passes state, reference, and dt to the chosen controller.

The inherited run() handles takeoff -> tracking -> landing, including checks
and command sending. Takeoff and landing use the base class's own PID.
"""

import math

from .body_rate_control import PIDController
from .body_rate_flight import BodyRateFlight, run_flight
from .body_rate_trajectories import circle_reference


class CircleDemo(BodyRateFlight):
    def __init__(self, crazyflie_id='cf1', takeoff_height=1.0, tracking_duration=10.0,
                 circle_radius=0.2, takeoff_duration=4.0, land_duration=4.0,
                 control_rate_hz=50.0):
        super().__init__(
            crazyflie_id=crazyflie_id, takeoff_height=takeoff_height,
            tracking_duration=tracking_duration, takeoff_duration=takeoff_duration,
            land_duration=land_duration, control_rate_hz=control_rate_hz,
            node_name='body_rate_circle_demo')
        self.circle_radius = self.declare_parameter('circle_radius', float(circle_radius)).value
        self._validate_circle()

    def _validate_circle(self):
        if not math.isfinite(self.circle_radius) or self.circle_radius <= 0:
            raise ValueError('circle_radius must be finite and positive')
        # The circle starts at its edge, so its opposite point is 2*r away.
        # Keep the hover margin for takeoff drift and tracking error.
        extent = 2 * self.circle_radius + self.HORIZONTAL_SAFETY_MARGIN
        if not math.isfinite(extent):
            raise ValueError('circle_radius is too large for a finite flight boundary')
        self.horizontal_safety_radius = extent

    def trajectory(self, t):
        """Override this method to use another trajectory generator."""
        return circle_reference(t, self.tracking_start_position, self.circle_radius,
                                self.tracking_duration, self.tracking_start_yaw_deg)

    def create_tracking_controller(self):
        """Select the tracking controller before arming; replace PIDController here."""
        return PIDController(self.thrust_base, self.thrust_min)


def main(args=None):
    run_flight(CircleDemo, args)
