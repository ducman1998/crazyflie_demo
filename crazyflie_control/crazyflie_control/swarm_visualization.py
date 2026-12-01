"""Render swarm bodies, TF and bounded trails outside the flight controller process."""

from collections import deque
import math
from pathlib import Path
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray
import yaml

from .state_estimate import StateEstimateReader
from .swarm_experiment import TRAJECTORY_POINT_LIMIT, trajectory_markers
from .swarm_support import drone_markers, drone_transform, global_frame_markers, swarm_inventory


class VisualizationStateReader(StateEstimateReader):
    def __init__(self, node, name):
        self.name = name
        super().__init__(node, name, max_message_age=node.state_timeout)

    def _callback(self, message):
        previous = self.state
        super()._callback(message)
        if (self.state is not previous and self.node.recording
                and (not self.state.frame_id or self.state.frame_id == self.node.frame_id)):
            self.node.points[self.name].append(tuple(float(x) for x in self.state.position))


class SwarmVisualization(Node):
    def __init__(self, **kwargs):
        super().__init__('swarm_visualization', **kwargs)
        share = Path(get_package_share_directory('crazyflie_control'))
        inventory_path = self.declare_parameter(
            'crazyflies_yaml_file', str(share / 'config/crazyflie_single_marker.yaml')).value
        with open(inventory_path, encoding='utf-8') as stream:
            self.inventory = swarm_inventory(yaml.safe_load(stream))
        self.frame_id = self.declare_parameter('frame_id', 'mocap').value
        self.position_source = self.declare_parameter('position_source', 'state_estimate').value
        # The mission YAML uses its node name, so read its display freshness default explicitly.
        params_path = self.declare_parameter(
            'params_file', str(share / 'config/swarm_takeoff_land.yaml')).value
        with open(params_path, encoding='utf-8') as stream:
            settings = yaml.safe_load(stream)['swarm_takeoff_land']['ros__parameters']
        self.state_timeout = float(self.declare_parameter(
            'state_timeout', settings.get('state_timeout', 0.3)).value)
        if not math.isfinite(self.state_timeout) or self.state_timeout <= 0:
            raise ValueError('state_timeout must be finite and positive')
        self.recording = self.position_source == 'tf'
        self.points = {spec.name: deque(maxlen=TRAJECTORY_POINT_LIMIT) for spec in self.inventory}
        if self.position_source == 'tf':
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.readers = {}
        else:
            self.readers = {spec.name: VisualizationStateReader(self, spec.name)
                            for spec in self.inventory}
        self.recording_subscription = self.create_subscription(
            Bool, '/swarm/recording', self.set_recording,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.marker_publisher = self.create_publisher(MarkerArray, '/swarm/positions', 1)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(0.1, self.publish_positions)
        self.get_logger().info(
            f'Independent RViz renderer: latest {TRAJECTORY_POINT_LIMIT} points per drone, 10 Hz')

    def set_recording(self, message):
        if message.data and not self.recording:
            for points in self.points.values():
                points.clear()
        self.recording = message.data

    def publish_positions(self):
        stamp, now = self.get_clock().now().to_msg(), time.monotonic()
        message = global_frame_markers(self.frame_id, stamp)
        message.markers.extend(trajectory_markers(self.points, self.frame_id, stamp).markers)
        transforms = []
        for spec in self.inventory:
            if self.position_source == 'tf':
                state, stale = None, False
                try:
                    transform = self.tf_buffer.lookup_transform(
                        self.frame_id, f'{spec.name}_mocap', Time())
                    translation = transform.transform.translation
                    state = SimpleNamespace(position=(translation.x, translation.y, translation.z))
                    age_ns = (self.get_clock().now().nanoseconds
                              - Time.from_msg(transform.header.stamp).nanoseconds)
                    stale = age_ns * 1e-9 > self.state_timeout
                    if self.recording and not stale:
                        self.points[spec.name].append(state.position)
                except TransformException:
                    pass
                message.markers.extend(drone_markers(
                    spec, state, self.frame_id, stamp, stale).markers)
                continue
            state = self.readers[spec.name].state
            if state is not None and state.frame_id and state.frame_id != self.frame_id:
                state = None
            stale = state is not None and now - state.received_at > self.state_timeout
            message.markers.extend(drone_markers(spec, state, self.frame_id, stamp, stale).markers)
            if state is not None and not stale:
                transforms.append(drone_transform(spec, state, self.frame_id, stamp))
        self.marker_publisher.publish(message)
        if transforms:
            self.tf_broadcaster.sendTransform(transforms)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SwarmVisualization()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
