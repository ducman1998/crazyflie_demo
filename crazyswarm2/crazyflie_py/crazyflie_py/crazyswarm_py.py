import rclpy

from . import genericJoystick
from .crazyflie import CrazyflieServer, TimeHelper


class Crazyswarm:

    def __init__(self, reference_frame='world', child_frame_template='{name}'):
        rclpy.init()

        self.allcfs = CrazyflieServer(reference_frame, child_frame_template)
        self.timeHelper = TimeHelper(self.allcfs)

        self.input = genericJoystick.Joystick(self.timeHelper)
