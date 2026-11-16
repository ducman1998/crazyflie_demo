"""Hover example using the reusable body-rate flight class."""

from .body_rate_flight import BodyRateFlight, run_flight


class BodyRateHoverDemo(BodyRateFlight):
    """Use the base class's stationary trajectory and default tracking PID."""

    def __init__(self, crazyflie_id='cf1', takeoff_height=1.0, hover_duration=3.0,
                 takeoff_duration=4.0, land_duration=3.0, control_rate_hz=50.0):
        super().__init__(
            crazyflie_id=crazyflie_id, takeoff_height=takeoff_height,
            tracking_duration=hover_duration, takeoff_duration=takeoff_duration,
            land_duration=land_duration, control_rate_hz=control_rate_hz,
            node_name='body_rate_hover_simple')


def main(args=None):
    run_flight(BodyRateHoverDemo, args)
