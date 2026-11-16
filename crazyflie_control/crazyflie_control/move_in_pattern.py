"""Take off, fly a colored rectangle, move to its center, and land."""

import math

from .demo_common import FlightDemo, run_demo, wrap_angle


EDGE_COLORS = ((255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 0))


class MoveInPattern(FlightDemo):
    def __init__(self):
        super().__init__('move_in_pattern')
        self.length = self.positive_parameter('rectangle_length', 1.0)
        self.width = self.positive_parameter('rectangle_width', 0.6)
        self.edge_duration = self.positive_parameter('edge_duration', 5.0)
        self.hover_duration = self.positive_parameter('hover_duration', 3.0)
        self.use_led_ring = self.declare_parameter('use_led_ring', True).value

    def color(self, rgb):
        if self.use_led_ring:
            self.set_firmware(dict(zip(
                ('ring.solidRed', 'ring.solidGreen', 'ring.solidBlue'), rgb)))

    def yaw(self):
        return math.radians(self.state().attitude_deg[2])

    def run(self):
        self.prepare()
        if self.use_led_ring:
            self.set_firmware({'ring.effect': 7})
            self.color(EDGE_COLORS[0])
        self.takeoff()
        self.sleep(self.hover_duration)
        heading = self.yaw()
        edges = ((self.length, 0, 0), (0, self.width, 0),
                 (-self.length, 0, 0), (0, -self.width, 0))
        for offset, color in zip(edges, EDGE_COLORS):
            self.color(color)
            self.go_to(offset, wrap_angle(heading - self.yaw()),
                       self.edge_duration, relative=True)
        self.go_to((self.length / 2, self.width / 2, 0),
                   wrap_angle(math.atan2(self.width, self.length) - self.yaw()),
                   self.edge_duration, relative=True)
        self.land()


def main(args=None):
    run_demo(MoveInPattern, args)
