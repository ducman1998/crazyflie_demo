"""Read firmware supervisor feedback independently of ROS service acceptance."""

import math
import time

from crazyflie_interfaces.msg import LogDataGeneric
from rclpy.qos import qos_profile_sensor_data

from .configuration import normalize_cf_id
from .state_estimate import StateEstimateUnavailable, message_is_fresh


class SupervisorReader:
    CAN_ARM = 1 << 0
    ARMED = 1 << 1
    AUTO_ARM = 1 << 2
    CAN_FLY = 1 << 3
    FLYING = 1 << 4
    TUMBLED = 1 << 5
    LOCKED = 1 << 6
    CRASHED = 1 << 7
    DECK_FAULT = 1 << 11

    def __init__(self, node, crazyflie_id):
        self.node = node
        self.topic = '/' + normalize_cf_id(crazyflie_id) + '/supervisor'
        self.info = self.timestamp = self.received_at = None
        self.subscription = node.create_subscription(
            LogDataGeneric, self.topic, self._callback, qos_profile_sensor_data)

    def _callback(self, message):
        if message.timestamp == self.timestamp or not message_is_fresh(self.node, message, 0.3):
            return
        if len(message.values) != 1:
            return
        value = message.values[0]
        if not math.isfinite(value) or not 0 <= value <= 65535 or value != int(value):
            return
        self.info, self.timestamp = int(value), message.timestamp
        self.received_at = time.monotonic()

    def snapshot(self, newer_than=0.0):
        if (self.received_at is None or self.received_at < newer_than
                or time.monotonic() - self.received_at > 0.3):
            raise StateEstimateUnavailable(
                f'Waiting for fresh firmware feedback on {self.topic}; '
                'restart server.launch.py after rebuilding')
        return self.info

    @classmethod
    def check_faults(cls, info):
        for mask, message in (
            (cls.LOCKED, 'Firmware is locked; reboot the drone before retrying'),
            (cls.CRASHED, 'Firmware reports a crash; inspect the drone and recover it'),
            (cls.TUMBLED, 'Firmware reports that the drone is tumbled'),
            (cls.DECK_FAULT, 'Firmware reports a deck fault'),
        ):
            if info & mask:
                raise RuntimeError(message)
