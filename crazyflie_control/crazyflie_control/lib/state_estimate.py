"""Decode one combined estimator packet; use monotonic time for freshness."""

from dataclasses import dataclass
import time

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


def decode_state(values, received_at, frame_id=''):
    """Validate the logged field ranges before accepting a combined packet.

    These are representation limits, not the mission's flight envelope. Real
    excessive tilt must still reach the supervisor instead of being hidden.
    """
    values = np.asarray(values, dtype=float)
    if values.shape != (9,) or not np.isfinite(values).all():
        raise ValueError('Expected 9 finite values: position, roll/pitch/yaw, velocity')
    # stateEstimateZ position/velocity are signed int16 millimetre fields.
    compressed = values[[0, 1, 2, 6, 7, 8]]
    if np.any(compressed < -32768) or np.any(compressed > 32767):
        raise ValueError('Position/velocity outside signed int16 telemetry range')
    # Firmware Euler angles are bounded by +/-180 degrees. Allow a small
    # rounding margin at the wrap boundary; never clamp corrupt values.
    if np.any(np.abs(values[3:6]) > 180.001):
        raise ValueError('Attitude outside +/-180 degree telemetry range')
    return StateEstimate(values[:3] * 0.001, values[6:9] * 0.001,
                         values[3:6].copy(), received_at, frame_id)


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
