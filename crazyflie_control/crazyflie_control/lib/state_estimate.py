"""Decode one combined estimator packet; use monotonic time for freshness."""

from dataclasses import dataclass
import time
import math

import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy
from crazyflie_interfaces.msg import LogDataGeneric

from .configuration import normalize_cf_id


class StateEstimateUnavailable(RuntimeError):
    pass


@dataclass(frozen=True)
class StateEstimate:
    position: np.ndarray
    velocity: np.ndarray
    attitude_deg: np.ndarray
    received_at: float
    frame_id: str = ''
    angular_velocity: np.ndarray | None = None  # standard body p/q/r, rad/s


def decode_state(values, received_at, frame_id=''):
    """Decode the 22-byte firmware log, with quaternion split into two ROS words."""
    values = np.asarray(values, dtype=float)
    if values.shape != (11,) or not np.isfinite(values).all():
        raise ValueError('Expected 11 finite compressed state values')
    signed = values[[0, 1, 2, 5, 6, 7, 8, 9, 10]]
    words = values[3:5]
    if (np.any(signed < -32768) or np.any(signed > 32767)
            or np.any(words < 0) or np.any(words > 65535)
            or np.any(values != np.floor(values))):
        raise ValueError('Compressed state outside integer telemetry range')
    packed = int(words[0]) | (int(words[1]) << 16)
    largest = packed >> 30
    q = np.zeros(4)
    remainder = packed
    for i in range(3, -1, -1):
        if i != largest:
            magnitude = remainder & 511
            negative = (remainder >> 9) & 1
            remainder >>= 10
            q[i] = (-1 if negative else 1) * magnitude / (511 * math.sqrt(2))
    residual = 1.0 - float(q @ q)
    if residual < -0.003:
        raise ValueError('Invalid compressed quaternion')
    q[largest] = math.sqrt(max(0.0, residual))
    q /= np.linalg.norm(q)
    x, y, z, w = q
    rpy = np.array([math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)),
                    math.asin(float(np.clip(2 * (w*y - z*x), -1, 1))),
                    math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))])
    # Keep the existing legacy Euler convention for visualization/monitor consumers.
    legacy_deg = np.rad2deg(rpy) * [1, -1, 1]
    # Firmware negates gyro.y for its legacy pitch convention; restore standard axes.
    rates = values[8:11] * [0.001, -0.001, 0.001]
    return StateEstimate(values[:3] * 0.001, values[5:8] * 0.001,
                         legacy_deg, received_at, frame_id, rates)


def message_is_fresh(node, message, max_age):
    """Reject transport backlog using the server's ROS receive timestamp."""
    stamp = message.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    # An unset header is accepted for older publishers; receive age still applies.
    return not stamp_ns or (node.get_clock().now().nanoseconds - stamp_ns) * 1e-9 <= max_age


class StateEstimateReader:
    def __init__(self, node, crazyflie_id, topic='state_estimate', max_message_age=0.2):
        self.node = node
        self.max_message_age = max_message_age
        self.topic = '/' + normalize_cf_id(crazyflie_id) + '/' + topic
        self.state = None
        self.timestamp = None
        self.subscription = node.create_subscription(
            LogDataGeneric, self.topic, self._callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _callback(self, message):
        # A repeated onboard timestamp must not keep frozen telemetry fresh.
        if message.timestamp == self.timestamp:
            return
        if not message_is_fresh(self.node, message, self.max_message_age):
            return
        try:
            state = decode_state(message.values, time.monotonic(), message.header.frame_id)
        except ValueError as error:
            self.node.get_logger().warning(
                f'{self.topic}: discarding invalid state sample: {error}',
                throttle_duration_sec=2.0)
            return
        self.timestamp, self.state = message.timestamp, state

    def snapshot(self, max_age=0.2):
        if self.state is None:
            raise StateEstimateUnavailable(f'Waiting for {self.topic}')
        age = time.monotonic() - self.state.received_at
        if age > max_age:
            raise StateEstimateUnavailable(f'{self.topic} is stale ({age:.3f} s)')
        # Node runs in one executor thread; callbacks and snapshots cannot race.
        return self.state
