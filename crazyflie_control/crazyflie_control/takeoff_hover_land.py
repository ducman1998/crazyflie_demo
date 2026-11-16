"""Take off, hold the measured position and heading, and land."""

import math

from .demo_common import FlightDemo, run_demo


class TakeoffHoverLand(FlightDemo):
    def __init__(self):
        super().__init__('takeoff_hover_land')
        self.hover_duration = self.positive_parameter('hover_duration', 3.0)

    def run(self):
        self.takeoff()
        state = self.state()
        self.go_to(state.position, math.radians(state.attitude_deg[2]), 1.0)
        self.get_logger().info(f'Holding measured position for {self.hover_duration:g} s')
        self.sleep(self.hover_duration)
        self.land()


def main(args=None):
    run_demo(TakeoffHoverLand, args)
