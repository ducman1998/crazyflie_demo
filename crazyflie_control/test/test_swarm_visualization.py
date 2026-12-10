"""Check retained RViz trails and stale-state handling without a radio server."""

from collections import deque
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from crazyflie_interfaces.msg import LogDataGeneric
import numpy as np
import rclpy
from visualization_msgs.msg import Marker
import yaml

from crazyflie_control.lib.state_estimate import StateEstimate
from crazyflie_control.lib.swarm_experiment import TRAJECTORY_POINT_LIMIT, trajectory_markers
from crazyflie_control.lib.swarm_support import SwarmDrone
from crazyflie_control.swarm_visualization import SwarmVisualization
import crazyflie_control.swarm_visualization as visualization_module


def test_trail_keeps_latest_points_without_truncating_input():
    points = {'cf2': [(1., 2., index / 1000) for index in range(600)]}
    marker, = trajectory_markers(points, 'world', Time(sec=12)).markers
    assert marker.type == Marker.LINE_STRIP and marker.action == Marker.ADD
    assert marker.header.frame_id == 'world' and marker.header.stamp.sec == 12
    assert len(marker.points) == TRAJECTORY_POINT_LIMIT
    assert [point.z for point in marker.points] == [index / 1000 for index in range(400, 600)]
    assert len(points['cf2']) == 600
    empty, = trajectory_markers({'cf2': []}, 'world', Time()).markers
    assert empty.action == Marker.DELETE


def test_stale_drone_stops_tf_updates_while_fresh_drone_keeps_updating(monkeypatch):
    now = [10.0]
    monkeypatch.setattr(visualization_module.time, 'monotonic', lambda: now[0])
    samples = {name: StateEstimate(np.array([0., 0., 0.5]), np.zeros(3), np.zeros(3), 10., 'mocap')
               for name in ('cf2', 'cf10')}
    transforms, markers = [], []
    node = SimpleNamespace(
        inventory=[SwarmDrone(name, (0, 0, 0), 0) for name in samples],
        readers={name: SimpleNamespace(state=sample) for name, sample in samples.items()},
        position_source='state_estimate', frame_id='mocap', state_timeout=0.5,
        points={name: deque() for name in samples},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        marker_publisher=SimpleNamespace(publish=markers.append),
        tf_broadcaster=SimpleNamespace(sendTransform=transforms.extend))
    SwarmVisualization.publish_positions(node)
    assert {transform.child_frame_id for transform in transforms} == {'cf2', 'cf10'}
    transforms.clear()
    now[0] += 1.
    samples['cf2'] = StateEstimate(np.zeros(3), np.zeros(3), np.zeros(3), now[0], 'mocap')
    node.readers['cf2'].state = samples['cf2']
    SwarmVisualization.publish_positions(node)
    assert {transform.child_frame_id for transform in transforms} == {'cf2'}
    assert any(marker.text == 'cf10-0 STALE' for marker in markers[-1].markers)


def test_renderer_needs_only_inventory_and_collects_state_trails(monkeypatch, tmp_path):
    # No obsolete mission YAML exists in this package-share fixture.
    (tmp_path / 'config').mkdir()
    inventory = {'robots': {'cf2': {'enabled': True, 'initial_position': [0, 0, 0],
                                  'uri': 'radio://0/10/2M/E7E7E7E702'}}}
    (tmp_path / 'config/crazyflie_single_marker.yaml').write_text(yaml.safe_dump(inventory))
    monkeypatch.setattr(visualization_module, 'get_package_share_directory', lambda name: str(tmp_path))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    rclpy.init(domain_id=98)
    node = None
    try:
        node = SwarmVisualization()
        reader = node.readers['cf2']
        for index in range(600):
            message = LogDataGeneric(timestamp=index, values=[0., 0., float(index), 0., 49152., 0., 0., 0., 0., 0., 0.])
            message.header.frame_id = 'mocap'
            reader._callback(message)
        assert len(node.points['cf2']) == TRAJECTORY_POINT_LIMIT
        assert node.points['cf2'][-1] == (0., 0., 0.599)
        reader._callback(message)  # A repeated sample must not add another point.
        assert len(node.points['cf2']) == TRAJECTORY_POINT_LIMIT
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
