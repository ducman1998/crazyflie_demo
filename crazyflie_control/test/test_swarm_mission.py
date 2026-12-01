"""Use isolated DDS mock drones to verify the actual swarm mission services."""

import csv
import os
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import uuid

import numpy as np
import pytest
import rclpy
from crazyflie_interfaces.msg import LogDataGeneric, Position, VelocityWorld
from crazyflie_interfaces.srv import Arm, Land, NotifySetpointsStop, Takeoff
from geometry_msgs.msg import Twist
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray
import yaml

from crazyflie_control.supervisor import SupervisorReader as Supervisor
from crazyflie_control.state_estimate import StateEstimate
from crazyflie_control.swarm_takeoff_land import GroundReadinessPending, SwarmTakeoffLand
from crazyflie_control.swarm_rotate_land import SwarmRotateLand
from crazyflie_control.swarm_visualization import SwarmVisualization
from crazyflie_control.connection_benchmark import ConnectionBenchmark


class MockSwarm(Node):
    def __init__(self, specs):
        super().__init__('mock_swarm_server')
        self.events, self.markers = [], []
        self.transforms, self.transform_times = [], []
        self.create_subscription(TFMessage, '/tf', self.record_transforms, 10)
        self.parameter_requests, self.marker_times = [], []
        self.parameters_service = self.create_service(
            SetParameters, '/crazyflie_server/set_parameters', self.record_parameters)
        self.started, self.tick = time.monotonic(), 0
        self.bad_preflight = self.reject_arm = self.reject_land = self.interrupt_on_velocity = None
        self.lose_feedback_on_velocity = self.drop_state = None
        self.interrupt_on_zero = None
        self.velocity_tau = {}
        self.velocity_bias = {}
        self.near_ground_velocity_bias = {}
        self.velocity_gain = {}
        self.xy_disturbance = {}
        self.mocap_bias = {}
        self.arming_delay = {}
        self.supervisor_override = {}
        self.landing_positions, self.stop_positions = {}, {}
        self.height_arrivals, self.velocity_subscriptions = {}, {}
        self.height_targets = {}
        self.descent_floor = {}
        self.feedback_history = []
        self.state_fault_once = {}
        self.never_climb = set()
        self.on_interrupt = lambda: None
        self.drones = {}
        self.mocap = self.create_publisher(NamedPoseArray, '/poses', 10)
        self.publish_poses = True
        self.create_subscription(MarkerArray, '/swarm/positions', self.record_markers, 10)
        for name, initial in specs.items():
            drone = {'position': list(initial), 'initial': list(initial),
                     'armed': False, 'flying': False, 'trajectory': None,
                     'target': None, 'velocity': np.zeros(3), 'low_level': False,
                     'coasting': False,
                     'last_feedback': time.monotonic(),
                     'ready_at': 0.0}
            drone['state_pub'] = self.create_publisher(
                LogDataGeneric, f'/{name}/state_estimate', 10)
            drone['supervisor_pub'] = self.create_publisher(
                LogDataGeneric, f'/{name}/supervisor', 10)
            self.drones[name] = drone
            for command, kind in (('arm', Arm), ('takeoff', Takeoff), ('land', Land),
                                  ('notify_setpoints_stop', NotifySetpointsStop)):
                self.create_service(kind, f'/{name}/{command}', self.handler(name, command))
            self.create_subscription(Twist, f'/{name}/cmd_vel_legacy', self.zero_handler(name), 10)
            self.velocity_subscriptions[name] = self.create_subscription(
                VelocityWorld, f'/{name}/cmd_velocity_world', self.velocity_handler(name), 10)
            self.create_subscription(Position, f'/{name}/cmd_position',
                                     lambda message, n=name: self.events.append(
                                         (n, 'position', message, time.monotonic())), 10)
        # Disabled-drone and global endpoints reveal accidental commands outside
        # the enabled inventory. All of these are remapped to the private test domain.
        self.create_subscription(VelocityWorld, '/cf3/cmd_velocity_world',
                                 self.velocity_handler('cf3'), 10)
        self.create_service(Land, '/all/land', self.handler('all', 'land'))
        self.create_timer(0.01, self.publish_feedback)

    def record_markers(self, message):
        self.markers.append(message)
        self.marker_times.append(time.monotonic())

    def record_transforms(self, message):
        self.transforms.extend(message.transforms)
        self.transform_times.extend([time.monotonic()] * len(message.transforms))

    def record_parameters(self, request, response):
        self.parameter_requests.append(request)
        response.results = [SetParametersResult(successful=True) for _ in request.parameters]
        return response

    def handler(self, name, command):
        def callback(request, response):
            self.events.append((name, command, request, time.monotonic()))
            if name not in self.drones:
                return response
            drone = self.drones[name]
            if command == 'arm' and not (request.arm and self.reject_arm == name):
                drone['armed'] = request.arm
                if request.arm:
                    drone['ready_at'] = time.monotonic() + self.arming_delay.get(name, 0.0)
            if command == 'notify_setpoints_stop':
                drone['low_level'] = False
                drone['target'] = None
            if command == 'land':
                self.landing_positions[name] = list(drone['position'])
            if (command in ('takeoff', 'land') and not drone['low_level']
                    and not (command == 'land' and self.reject_land == name)):
                duration = request.duration.sec + request.duration.nanosec * 1e-9
                drone['trajectory'] = (time.monotonic(), duration,
                                       drone['position'][2], float(request.height))
            return response
        return callback

    def velocity_handler(self, name):
        def callback(message):
            self.events.append((name, 'velocity', message, time.monotonic()))
            if name not in self.drones:
                return
            drone = self.drones[name]
            first_command = not drone['low_level']
            if first_command and name in self.xy_disturbance:
                drone['position'][:2] = [p + delta for p, delta in zip(
                    drone['position'][:2], self.xy_disturbance[name])]
            drone['low_level'], drone['trajectory'], drone['flying'] = True, None, True
            drone['target'] = np.array([message.vel.x, message.vel.y, message.vel.z])
            if first_command and self.lose_feedback_on_velocity == name:
                self.drop_state = 'cf2'
            if first_command and self.interrupt_on_velocity == name:
                self.on_interrupt()
        return callback

    def zero_handler(self, name):
        def callback(message):
            self.events.append((name, 'zero', message, time.monotonic()))
            assert message.linear.z == 0.0
            self.stop_positions.setdefault(name, list(self.drones[name]['position']))
            self.drones[name]['flying'] = False
            self.drones[name]['low_level'] = False
            self.drones[name]['coasting'] = True
            self.drones[name]['target'] = self.drones[name]['trajectory'] = None
            if self.interrupt_on_zero == name:
                self.interrupt_on_zero = None
                self.on_interrupt()
        return callback

    def publish_feedback(self):
        self.tick += 1
        poses = []
        for name, drone in self.drones.items():
            now = time.monotonic()
            dt = now - drone['last_feedback']
            drone['last_feedback'] = now
            velocity = np.zeros(3)
            if drone['coasting']:
                # With zero thrust the last few centimetres are a short fall,
                # followed by stationary contact at this drone's physical floor.
                velocity = drone['velocity'].copy()
                velocity[2] -= 9.81 * dt
                drone['position'] = [p + float(v) * dt
                                     for p, v in zip(drone['position'], velocity)]
                floor = self.descent_floor.get(name, drone['initial'][2])
                if drone['position'][2] <= floor:
                    drone['position'][2] = floor
                    velocity[:] = 0.0
                drone['velocity'] = velocity.copy()
            if drone['low_level'] and drone['target'] is not None:
                target = drone['target'] * self.velocity_gain.get(name, 1.0)
                target[2] += self.velocity_bias.get(name, 0.0)
                if name in self.near_ground_velocity_bias:
                    height, bias = self.near_ground_velocity_bias[name]
                    clearance = drone['position'][2] - drone['initial'][2]
                    target[2] += bias * np.clip(1.0 - clearance / height, 0.0, 1.0)
                fraction = 1.0 - np.exp(-dt / self.velocity_tau.get(name, 0.02))
                velocity = drone['velocity'] + fraction * (target - drone['velocity'])
                if name in self.never_climb:
                    velocity[2] = 0.0
                for axis in range(3):
                    drone['position'][axis] += velocity[axis] * dt
                floor = self.descent_floor.get(name, drone['initial'][2])
                if drone['position'][2] < floor:
                    drone['position'][2], velocity[2] = floor, 0.0
                drone['velocity'] = velocity.copy()
            if drone['trajectory'] is not None:
                started, duration, z0, z1 = drone['trajectory']
                fraction = min(1.0, (time.monotonic() - started) / duration)
                drone['position'][2] = z0 + fraction * (z1 - z0)
                if fraction < 1.0:
                    velocity[2] = (z1 - z0) / duration
            info = Supervisor.ARMED if drone['armed'] else Supervisor.CAN_ARM
            if drone['armed'] and now >= drone['ready_at']:
                info |= Supervisor.CAN_FLY
            if drone['flying']:
                info |= Supervisor.FLYING
            info = self.supervisor_override.get(name, info)
            drone['supervisor_pub'].publish(LogDataGeneric(
                timestamp=self.tick, values=[float(info)]))
            point = np.array(drone['position'])
            if self.bad_preflight == name:
                point[0] += 0.5 * (time.monotonic() - self.started)
            message = LogDataGeneric(timestamp=self.tick, values=[
                *[float(value * 1000) for value in point],
                0.0, 0.0, 0.0, *[float(value * 1000) for value in velocity]])
            message.header.frame_id = 'mocap'
            if (name in self.state_fault_once and drone['low_level']
                    and point[2] > drone['initial'][2] + 0.1):
                message.values = [float(value) for value in self.state_fault_once.pop(name)]
            if name != self.drop_state:
                drone['state_pub'].publish(message)
            self.feedback_history.append((name, point.copy(), velocity.copy(), now))
            target_height = self.height_targets.get(name)
            if (target_height is not None and abs(point[2] - target_height) <= 0.03
                    and np.linalg.norm(velocity) <= 0.1):
                self.height_arrivals.setdefault(name, now)
            pose = NamedPose(name=name)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
                float(value) for value in drone['position'])
            pose.pose.position.z += self.mocap_bias.get(name, 0.0)
            poses.append(pose)
        if self.publish_poses:
            self.mocap.publish(NamedPoseArray(poses=poses))


@pytest.fixture
def swarm(monkeypatch, tmp_path, request):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    namespace = '/swarm_mission_test_' + uuid.uuid4().hex
    specs = {'cf10': [1.0, 0.0, 0.03], 'cf2': [-1.0, 0.0, 0.02]}
    rotation = getattr(request, 'param', None) == 'rotation_estimator'
    if rotation:
        specs = {'cf10': [0.3, 0.0, 0.03], 'cf2': [-0.3, 0.0, 0.02]}
    if getattr(request, 'param', None) == 'uneven_ground':
        specs['cf10'][2] = 0.13
    if getattr(request, 'param', None) == 'four_default_timing':
        specs = {f'cf{number}': [0.30 * (number - 10.5), 0.0, 0.02]
                 for number in range(9, 13)}
    if getattr(request, 'param', None) == 10:
        specs = {f'cf{number}': [float(number - 15), 0.0, 0.02]
                 for number in reversed(range(11, 21))}
    inventory = {'robots': {
        name: {'enabled': True, 'initial_position': initial,
               'uri': f'radio://{index}/20/2M/E7E7E7E7{int(name[2:]):02X}'}
        for index, (name, initial) in enumerate(specs.items())}}
    inventory['robots']['cf3'] = {'enabled': False}
    inventory_path = tmp_path / 'inventory.yaml'
    inventory_path.write_text(yaml.safe_dump(inventory))
    config = {'swarm_takeoff_land': {'ros__parameters': {
        'crazyflies_yaml_file': str(inventory_path),
        'experiment_directory': str(tmp_path / 'experiments'),
        'preflight_window': 0.25, 'preflight_min_samples': 10, 'preflight_timeout': 4.0,
        'takeoff_duration': 0.4, 'hover_duration': 0.05, 'land_duration': 0.2,
        'descent_duration': 0.4, 'phase_timeout': 2.0, 'landing_speed': 0.20,
        'landing_max_acceleration': 25.0,
        # Scale the simulated flight speed/gains with the shortened mission.
        'velocity_kp_z': 10.0, 'velocity_kp_xy': 4.0,
        'max_vertical_speed': 5.0,
    }}}
    if getattr(request, 'param', None) in ('default_timing', 'four_default_timing', 'fifteen_hz'):
        config['swarm_takeoff_land']['ros__parameters'].update(
            takeoff_duration=3.0, descent_duration=3.0, phase_timeout=5.0,
            control_rate_hz=25.0, velocity_kp_z=2.0, velocity_kp_xy=1.5,
            max_vertical_speed=0.60, landing_speed=0.08, landing_max_acceleration=0.40)
        if request.param == 'fifteen_hz':
            config['swarm_takeoff_land']['ros__parameters']['control_rate_hz'] = 15.0
    if getattr(request, 'param', None) == 'configured_landing':
        settings_path = Path(__file__).parents[1] / 'config/swarm_takeoff_land.yaml'
        settings = yaml.safe_load(settings_path.read_text())['swarm_takeoff_land']['ros__parameters']
        # Keep test preflight/hover timing, but exercise the installed mission's
        # control gains, command rate, descent settings, and completion limits.
        config['swarm_takeoff_land']['ros__parameters'].update(
            {name: value for name, value in settings.items()
             if not name.startswith('preflight_') and name != 'hover_duration'})
    if rotation:
        config['swarm_takeoff_land']['ros__parameters'].update(
            rotation_rounds=1, rotation_period=2.0, rotation_ramp_duration=0.2,
            max_horizontal_speed=2.0, max_rotation_acceleration=10.0)
    # Existing scenarios exercise a common height; the layer scenario explicitly
    # exercises the new position-based assignment with different ground offsets.
    config['swarm_takeoff_land']['ros__parameters']['altitude_layers'] = (
        3 if getattr(request, 'param', None) == 'layered' else 1)
    config_path = tmp_path / 'mission.yaml'
    config_path.write_text(yaml.safe_dump(config))
    args = ['--ros-args', '--params-file', str(config_path)]
    topics = ['/poses', '/tf', '/swarm/positions', '/swarm/recording',
              '/cf3/cmd_velocity_world', '/all/land',
              '/crazyflie_server/set_parameters']
    for name in specs:
        topics.extend(f'/{name}/{suffix}' for suffix in (
            'state_estimate', 'supervisor', 'takeoff', 'land', 'arm',
            'notify_setpoints_stop', 'cmd_vel_legacy', 'cmd_position', 'cmd_velocity_world'))
    for topic in topics:
        args.extend(['-r', f'{topic}:={namespace}{topic}'])
    rclpy.init(args=args, domain_id=97)
    server = MockSwarm(specs)
    if rotation:
        server.publish_poses = False
    visualization = SwarmVisualization(parameter_overrides=[
        Parameter('crazyflies_yaml_file', value=str(inventory_path)),
        Parameter('params_file', value=str(config_path))])
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    executor.add_node(visualization)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    node = SwarmRotateLand() if rotation else SwarmTakeoffLand()
    server.height_targets = {drone.spec.name: drone.flight_height for drone in node.drones}
    # Retain the motor-stop handshake while shortening only simulated timing.
    monkeypatch.setattr(node, 'MOTOR_STOP_MIN_DURATION', 0.04)
    monkeypatch.setattr(node, 'MOTOR_STOP_TIMEOUT', 1.0)
    monkeypatch.setattr(node, 'SETTLE_DURATION', 0.02)
    # Sequence/recovery tests exercise flight directly. Dedicated tests below
    # supply simulated keyboard input and verify the post-preflight preview gate.
    monkeypatch.setattr(node, 'wait_for_enter', lambda: None)
    server.on_interrupt = lambda: setattr(node, 'stop_requested', True)
    try:
        yield node, server
    finally:
        node.destroy_node()
        executor.shutdown()
        thread.join(timeout=2)
        visualization.destroy_node()
        server.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_preview_uses_server_telemetry_without_resetting_estimators(swarm):
    node, server = swarm
    assert sum(subscription.topic_name.endswith('/poses') for subscription in node.subscriptions) == 1
    assert not any(publisher.topic_name.endswith(('/swarm/positions', '/tf'))
                   for publisher in node.publishers)
    node.wait(0.2, monitor=False)
    assert server.marker_times
    assert {transform.child_frame_id for transform in server.transforms} == {'cf2', 'cf10'}
    assert all(transform.header.frame_id == node.frame_id for transform in server.transforms)
    assert not server.parameter_requests
    assert not server.events


@pytest.mark.parametrize('swarm', ['rotation_estimator'], indirect=True)
def test_rotation_completes_without_poses_and_records_only_estimator_positions(swarm):
    node, server = swarm
    assert not any(subscription.topic_name.endswith('/poses')
                   for subscription in node.subscriptions)
    assert node.mocap_cache is None
    assert all(drone.mocap is None for drone in node.drones)
    node.run()
    assert node.experiment.metadata['status'] == 'completed'
    assert node.experiment.metadata['settings']['position_feedback'] == 'state_estimate'
    assert any(row['phase'] == 'rotating' for row in node.experiment.rows)
    assert all(row[key] is None for row in node.experiment.rows
               for key in ('mocap_x_m', 'mocap_y_m', 'mocap_z_m'))
    assert all(drone.phase == 'landed' for drone in node.drones)
    assert all(not drone['armed'] for drone in server.drones.values())


@pytest.mark.parametrize('swarm', ['rotation_estimator'], indirect=True)
def test_rotation_filters_corrupt_packet_and_completes(swarm):
    node, server = swarm
    server.state_fault_once['cf10'] = [
        295, -26179, 23041, -4.1401385353425715e17,
        -1.0679989531636735e-10, 6.306670231743765e22, -17558, -20906, -19030]
    node.run()
    assert node.experiment.metadata['status'] == 'completed'
    assert all(drone.phase == 'landed' for drone in node.drones)
    assert not any(command == 'land' for _, command, _, _ in server.events)
    assert all(abs(row['roll_deg']) <= 180 for row in node.experiment.rows)
    assert not server.state_fault_once  # The mock actually sent the injected sample.


@pytest.mark.parametrize('swarm', ['rotation_estimator'], indirect=True)
def test_real_tilt_sample_still_reaches_mission_attitude_check(swarm):
    node, _ = swarm
    node.wait(0.15, monitor=False)
    drone = next(drone for drone in node.drones if drone.spec.name == 'cf10')
    # Deliver through the actual reader, then check before a newer DDS sample
    # replaces it. A one-shot DDS tilt packet may be skipped by depth-one QoS.
    drone.reader._callback(LogDataGeneric(
        timestamp=drone.reader.timestamp + 1,
        values=[300.0, 0.0, 30.0, 35.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert drone.reader.state.attitude_deg[0] == 35.0
    with pytest.raises(RuntimeError, match='cf10: Roll/pitch exceeds 30 degrees'):
        node.sensors(drone)


@pytest.mark.parametrize('swarm', ['rotation_estimator'], indirect=True)
def test_rotation_without_poses_still_rejects_stale_state_and_initial_position_error(swarm):
    node, _ = swarm
    node.wait(0.15, monitor=False)
    drone = node.drones[0]
    state = drone.reader.state
    drone.reader.state = StateEstimate(state.position, state.velocity, state.attitude_deg,
                                       time.monotonic() - 0.45, state.frame_id)
    with pytest.raises(RuntimeError, match='state_estimate.*stale'):
        node.sensors(drone)
    drone.reader.state = StateEstimate(
        state.position + [0.0, 0.0, 0.2], state.velocity, state.attitude_deg,
        time.monotonic(), state.frame_id)
    with pytest.raises(RuntimeError, match='estimator position error=') as error:
        node.monitor()
    assert '/poses' not in str(error.value)


def test_armed_connection_bench_arms_before_velocity_and_stops_motors_before_disarming(swarm):
    mission, server = swarm
    bench = ConnectionBenchmark(parameter_overrides=[
        Parameter('crazyflies_yaml_file', value=mission.get_parameter('crazyflies_yaml_file').value),
        Parameter('gui', value=False), Parameter('arm_drones', value=True),
        Parameter('props_removed', value=True), Parameter('arm_timeout', value=2.0)])
    bench.MOTOR_STOP_MIN_DURATION = 0.04
    executor = SingleThreadedExecutor()
    executor.add_node(bench)
    receiver = threading.Thread(target=executor.spin, daemon=True)
    receiver.start()
    try:
        bench.start_armed_bench()
        time.sleep(0.10)
    finally:
        try:
            bench.stop_command_traffic()
        finally:
            executor.shutdown()
            receiver.join(timeout=2)
            bench.destroy_node()
    assert not bench.arm_requested_names
    for name in server.drones:
        events = [(command, request, at) for n, command, request, at in server.events if n == name]
        armed_at = next(at for command, request, at in events if command == 'arm' and request.arm)
        velocity = [(request, at) for command, request, at in events if command == 'velocity']
        assert velocity and all(at > armed_at for _, at in velocity)
        assert all((msg.vel.x, msg.vel.y, msg.vel.z, msg.yaw_rate) == (0, 0, 0, 0)
                   for msg, _ in velocity)
        stopped_at = next(at for command, _, at in events if command == 'zero')
        disarmed_at = next(at for command, request, at in events if command == 'arm' and not request.arm)
        assert max(at for _, at in velocity) < stopped_at < disarmed_at
        assert not server.drones[name]['armed']


def test_brief_marker_gap_is_allowed_without_relaxing_onboard_state_freshness(swarm):
    node, _ = swarm
    node.wait(0.15, monitor=False)
    drone = node.drones[0]
    drone.mocap.received_at = time.monotonic() - 0.45
    node.sensors(drone)  # A gap longer than state_timeout still fits mocap_timeout.
    drone.mocap.received_at = time.monotonic() - 0.70
    with pytest.raises(RuntimeError, match='Mocap /poses.*missing/stale'):
        node.sensors(drone)
    drone.mocap.received_at = time.monotonic()
    state = drone.reader.state
    drone.reader.state = StateEstimate(state.position, state.velocity, state.attitude_deg,
                                       time.monotonic() - 0.45, state.frame_id)
    with pytest.raises(RuntimeError, match='state_estimate.*stale'):
        node.sensors(drone)


@pytest.mark.parametrize('swarm', ['layered'], indirect=True)
def test_layered_takeoff_holds_distinct_altitudes_then_lands_at_each_ground(swarm):
    node, server = swarm
    assert sorted(drone.flight_height for drone in node.drones) == pytest.approx([0.50, 0.65])
    node.run()
    for drone in node.drones:
        hover = [row for row in node.experiment.rows
                 if row['drone'] == drone.spec.name and row['phase'] == 'hovering']
        assert hover
        assert all(row['reference_z_m'] == pytest.approx(drone.flight_height) for row in hover)
        assert drone.phase == 'landed'
        assert server.drones[drone.spec.name]['position'][2] == pytest.approx(drone.ground_z)


def test_stale_drone_stops_tf_updates_while_fresh_drone_keeps_updating(swarm):
    node, server = swarm
    node.wait(0.2, monitor=False)
    assert {transform.child_frame_id for transform in server.transforms} == {'cf2', 'cf10'}
    server.drop_state = 'cf10'
    node.wait(node.state_timeout + 0.2, monitor=False)
    count = len(server.transforms)
    node.wait(0.2, monitor=False)
    assert {transform.child_frame_id for transform in server.transforms[count:]} == {'cf2'}


def test_completed_experiment_keeps_trails_and_saves_reviewable_flight_data(swarm):
    node, server = swarm
    node.run()
    count = len(node.experiment.rows)
    node.wait(0.15, monitor=False)
    assert len(node.experiment.rows) == count
    trails = [marker for marker in server.markers[-1].markers
              if marker.ns == 'swarm_trajectories' and marker.action == marker.ADD]
    assert {marker.id for marker in trails} == {2, 10}
    assert all(10 < len(marker.points) <= 200 for marker in trails)
    frozen_points = [[(point.x, point.y, point.z) for point in marker.points] for marker in trails]
    node.wait(0.15, monitor=False)
    assert frozen_points == [[(point.x, point.y, point.z) for point in marker.points]
                             for marker in server.markers[-1].markers
                             if marker.ns == 'swarm_trajectories' and marker.action == marker.ADD]
    directory = node.save_experiment()
    with (directory / 'telemetry.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert {row['drone'] for row in rows} == {'cf2', 'cf10'}
    assert {'ascending', 'velocity_descending', 'stopping'} <= {row['phase'] for row in rows}
    metadata = yaml.safe_load((directory / 'experiment.yaml').read_text())
    assert metadata['status'] == 'completed'
    assert all(drone['phase'] == 'landed' for drone in metadata['final_state'].values())
    assert (directory / 'overview.png').is_file()


def test_mission_no_longer_requires_the_reset_parameter_service(swarm):
    node, server = swarm
    server.destroy_service(server.parameters_service)
    node.run()
    assert not server.parameter_requests
    assert all(drone.phase == 'landed' for drone in node.drones)


def test_velocity_flight_reaches_global_goals_and_lands_only_enabled_drones_together(swarm):
    node, server = swarm
    server.reject_land = 'cf10'  # A normal landing must not depend on this service.
    started = time.monotonic()
    node.run()
    assert not server.parameter_requests
    assert min(at for _, command, _, at in server.events if command == 'arm') - started >= 0.15
    enabled = {'cf2', 'cf10'}
    assert {name for name, _, _, _ in server.events} == enabled
    assert not any(command in ('takeoff', 'position', 'land')
                   for _, command, _, _ in server.events)
    commands = [(name, message, at) for name, command, message, at in server.events
                if command == 'velocity']
    cycles = {}
    for name, message, _ in commands:
        assert message.header.frame_id == 'mocap'
        assert np.hypot(message.vel.x, message.vel.y) <= node.max_horizontal_speed + 1e-6
        assert abs(message.vel.z) <= node.max_vertical_speed + 1e-6
        assert abs(message.yaw_rate) <= node.max_yaw_rate + 1e-6
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        cycles.setdefault(stamp, {})[name] = message.vel.z
    assert len(cycles) > 30
    assert all(set(cycle) == enabled for cycle in cycles.values())
    assert set(server.height_arrivals) == enabled
    for name in enabled:
        velocities = [message.vel.z for n, message, _ in commands if n == name]
        assert max(velocities) > 0.1 and min(velocities) < -0.1
    armed_times = [at for _, command, request, at in server.events
                   if command == 'arm' and request.arm]
    assert len(armed_times) == 2
    assert max(armed_times) < min(at for _, _, at in commands)
    for name in enabled:
        last_command_at = max(at for n, _, at in commands if n == name)
        notifications = [at for n, command, _, at in server.events
                         if n == name and command == 'notify_setpoints_stop']
        assert len(notifications) == 1  # Only the pre-arming priority reset.
        assert notifications[0] < min(armed_times)
        zero_at = next(at for n, command, _, at in server.events if n == name and command == 'zero')
        assert last_command_at < zero_at
        clearance = server.stop_positions[name][2] - server.drones[name]['initial'][2]
        assert 0 <= clearance <= node.landing_stop_height
        assert server.drones[name]['position'][2] == pytest.approx(
            server.drones[name]['initial'][2])
        assert [message.vel.z for n, message, _ in commands if n == name][-1] < 0
    assert all(not d.takeoff_requested and not d.arm_requested for d in node.drones)
    assert all(not d['armed'] for d in server.drones.values())
    for name in ('cf2', 'cf10'):
        zero_at = next(at for n, command, _, at in server.events if n == name and command == 'zero')
        disarm_at = next(at for n, command, request, at in server.events
                         if n == name and command == 'arm' and not request.arm)
        assert disarm_at - zero_at >= node.MOTOR_STOP_MIN_DURATION
    node.wait(0.15, monitor=False)
    assert server.markers
    assert {m.id for m in server.markers[-1].markers
            if m.ns == 'swarm_positions'} == {2, 10}


def test_landing_cutoff_requires_both_heights_and_never_resumes_velocity(swarm, monkeypatch):
    node, _ = swarm
    monkeypatch.setattr(node, 'monitor', lambda: None)
    heights, commands, stops = {}, {}, {}
    for drone in node.drones:
        name = drone.spec.name
        drone.ground_z = drone.spec.initial_position[2]
        drone.phase = 'velocity_descending'
        heights[name], commands[name], stops[name] = (0.2, 0.2), [], []
        drone.velocity_publisher = SimpleNamespace(
            publish=commands[name].append, get_subscription_count=lambda: 1)
        drone.stop_publisher = SimpleNamespace(publish=stops[name].append)

    def feedback(drone):
        estimated, measured = heights[drone.spec.name]
        position = np.array([*drone.spec.initial_position[:2], drone.ground_z + estimated])
        mocap = np.array([*drone.spec.initial_position[:2], drone.ground_z + measured])
        return StateEstimate(position, np.zeros(3), np.zeros(3), time.monotonic()), mocap, 0

    monkeypatch.setattr(node, 'sensors', feedback)
    node.height_trajectory = (1.0, 0.03, 3.0)
    node.trajectory_started = time.monotonic()
    node.reference_z = 1.0
    for estimated, measured in ((0.049, 0.051), (0.051, 0.049)):
        heights['cf2'] = estimated, measured
        node.publish_velocity_setpoints()
        assert not node.drones[0].landing_cutoff
        assert not stops['cf2']
    assert len(commands['cf2']) == 2
    heights['cf2'] = 0.049, 0.049
    node.publish_velocity_setpoints()
    assert node.drones[0].landing_cutoff
    assert not node.drones[0].touchdown_confirmed
    assert stops['cf2']
    assert not stops['cf10']
    # A bounce or estimate shift cannot reactivate the stopped velocity loop.
    heights['cf2'] = 0.08, 0.08
    node.publish_velocity_setpoints()
    assert len(commands['cf2']) == 2
    assert len(commands['cf10']) == 4


def test_each_drone_stops_velocity_at_its_own_height_while_others_keep_descending(swarm, monkeypatch):
    node, server = swarm
    land_all = node.land_all

    def slower_second_descent():
        server.velocity_gain['cf10'] = 0.6
        return land_all()

    monkeypatch.setattr(node, 'land_all', slower_second_descent)
    node.run()
    first_cutoff = next(at for name, command, _, at in server.events
                        if name == 'cf2' and command == 'zero')
    assert any(name == 'cf10' and command == 'velocity' and at > first_cutoff
               for name, command, _, at in server.events)
    for name in server.drones:
        cutoff = next(at for n, command, _, at in server.events if n == name and command == 'zero')
        assert not any(n == name and command == 'velocity' and at > cutoff
                       for n, command, _, at in server.events)
        assert 0 <= (server.stop_positions[name][2] - server.drones[name]['initial'][2]) <= 0.05
        grounded = next(at for n, position, velocity, at in server.feedback_history
                        if n == name and at >= cutoff
                        and abs(position[2] - server.drones[name]['initial'][2]) < 0.008
                        and np.linalg.norm(velocity) < 0.1)
        disarmed = next(at for n, command, request, at in server.events
                        if n == name and command == 'arm' and not request.arm)
        assert disarmed > grounded


def test_drifting_estimator_blocks_the_swarm_before_prompting_or_arming(swarm, monkeypatch):
    node, server = swarm
    prompts = []
    monkeypatch.setattr(node, 'wait_for_enter', lambda: prompts.append(True))
    server.bad_preflight = 'cf10'
    node.preflight_timeout = 0.8
    with pytest.raises(RuntimeError, match='Preflight failed; no takeoffs'):
        node.run()
    assert not server.events
    assert not prompts


def test_rejected_arming_blocks_takeoff_for_every_drone_and_disarms_the_swarm(swarm):
    node, server = swarm
    server.reject_arm = 'cf10'
    with pytest.raises(RuntimeError, match='swarm arming'):
        node.run()
    moves = [(name, command) for name, command, _, _ in server.events
             if command in ('position', 'velocity', 'takeoff', 'land')]
    assert moves == []
    assert all(not drone['armed'] for drone in server.drones.values())


@pytest.mark.parametrize('swarm', [None, 'rotation_estimator'], indirect=True)
def test_interrupt_requests_all_active_landings_before_waiting_for_cleanup(swarm):
    node, server = swarm
    server.interrupt_on_velocity = 'cf10'
    with pytest.raises(InterruptedError):
        node.run()
    landings = [(name, at) for name, command, _, at in server.events if command == 'land']
    assert [name for name, _ in landings] == ['cf2', 'cf10']
    first_zero = next(at for _, command, _, at in server.events if command == 'zero')
    assert all(at < first_zero for _, at in landings)
    assert all(not drone['armed'] for drone in server.drones.values())


def test_interrupt_at_cutoff_finishes_touchdown_without_restarting_that_drone(swarm):
    node, server = swarm
    server.interrupt_on_zero = 'cf10'
    with pytest.raises(InterruptedError):
        node.run()
    assert not any(name == 'cf10' and command == 'land'
                   for name, command, _, _ in server.events)
    assert all(drone.phase == 'landed' for drone in node.drones)
    assert node.drones[1].touchdown_confirmed
    assert all(not drone['armed'] for drone in server.drones.values())


@pytest.mark.parametrize('swarm', [None, 'rotation_estimator'], indirect=True)
def test_lost_state_lands_every_active_drone_without_disarming_an_unconfirmed_touchdown(swarm):
    node, server = swarm
    server.lose_feedback_on_velocity = 'cf10'
    # Let feedback age out before cf2 moves far enough to trigger the independent
    # estimator/mocap disagreement check during its concurrent ascent.
    server.velocity_tau['cf2'] = 2.0
    node.state_timeout = 0.1
    with pytest.raises(RuntimeError, match='cf2.*stale'):
        node.run()
    assert {name for name, command, _, _ in server.events if command == 'velocity'} == {'cf2', 'cf10'}
    assert [name for name, command, _, _ in server.events if command == 'land'] == ['cf2', 'cf10']
    assert server.drones['cf2']['armed']
    assert not server.drones['cf10']['armed']
    assert not any(name == 'cf2' and command == 'zero' for name, command, _, _ in server.events)
    assert node.drones[0].takeoff_requested  # Unknown touchdown must remain unresolved.
    assert not node.drones[1].takeoff_requested


def test_hover_waits_for_the_slowest_drone_to_reach_height_and_stop(swarm, monkeypatch):
    node, server = swarm
    server.velocity_tau['cf10'] = 0.08
    observed = {}
    land_all = node.land_all

    def begin_descent():
        observed['descent_at'] = time.monotonic()
        return land_all()

    monkeypatch.setattr(node, 'land_all', begin_descent)
    node.run()
    assert observed['descent_at'] - max(server.height_arrivals.values()) >= node.hover_duration
    assert all(drone.phase == 'landed' for drone in node.drones)


def test_stuck_drone_does_not_hold_back_climb_but_blocks_shared_hover(swarm, monkeypatch):
    node, server = swarm
    server.never_climb.add('cf10')
    hover_started = []
    land_all = node.land_all

    def begin_descent():
        hover_started.append(time.monotonic())
        return land_all()

    monkeypatch.setattr(node, 'land_all', begin_descent)
    with pytest.raises(RuntimeError, match='all drones reaching assigned altitude layers'):
        node.run()
    # The healthy drone must reach the target while its neighbour stays on the
    # ground. Only the final all-at-height check may hold up the shared mission.
    assert node.reference_z == pytest.approx(node.takeoff_height)
    assert 'cf2' in server.height_arrivals
    assert 'cf10' not in server.height_arrivals
    first_command_at = min(at for _, command, _, at in server.events if command == 'velocity')
    assert server.height_arrivals['cf2'] - first_command_at < node.takeoff_duration + 0.5
    assert not hover_started
    assert {name for name, command, _, _ in server.events if command == 'velocity'} == {'cf2', 'cf10'}
    landings = [(name, at) for name, command, _, at in server.events if command == 'land']
    assert [name for name, _ in landings] == ['cf2', 'cf10']
    first_zero = next(at for _, command, _, at in server.events if command == 'zero')
    assert all(at < first_zero for _, at in landings)
    assert all(not drone['armed'] for drone in server.drones.values())


def test_persistent_height_error_prevents_hover_and_recovers_every_drone(swarm):
    node, server = swarm
    server.velocity_bias['cf10'] = -0.8
    with pytest.raises(RuntimeError, match='all drones reaching assigned altitude layers'):
        node.run()
    # A transient height crossing during ascent is allowed. Persistent error
    # at the final rendezvous must still prevent the shared hover/descent.
    assert node.reference_z == pytest.approx(node.takeoff_height)
    assert (abs(server.landing_positions['cf10'][2] - node.takeoff_height)
            > node.height_tolerance)
    assert {name for name, command, _, _ in server.events if command == 'land'} == {'cf2', 'cf10'}
    assert all(not drone['armed'] for drone in server.drones.values())


def test_excessive_final_spread_blocks_shared_hover_and_recovers_the_swarm(swarm):
    node, server = swarm
    server.velocity_bias.update(cf2=0.40, cf10=-0.40)
    with pytest.raises(RuntimeError, match='altitude error spread=.*max_altitude_spread'):
        node.run()
    assert node.reference_z == pytest.approx(node.takeoff_height)
    assert all(abs(drone.vertical_integral) <= node.max_vertical_integral
               for drone in node.drones)
    assert all(not drone['armed'] for drone in server.drones.values())


def test_disagreement_between_mocap_and_estimator_blocks_height_confirmation(swarm):
    node, server = swarm
    server.mocap_bias['cf10'] = 0.08
    with pytest.raises(RuntimeError, match='cf10: estimator z=.*mocap z='):
        node.run()
    assert node.reference_z == pytest.approx(node.takeoff_height)
    height = server.landing_positions['cf10'][2]
    assert abs(height - node.takeoff_height) > node.height_tolerance
    assert abs(height + server.mocap_bias['cf10'] - node.takeoff_height) < node.height_tolerance
    assert not any(name == 'cf10' and command == 'zero' for name, command, _, _ in server.events)
    assert server.drones['cf10']['armed']  # Mocap cannot confirm this touchdown either.
    assert not server.drones['cf2']['armed']


def test_stalled_velocity_descent_does_not_count_as_touchdown(swarm, monkeypatch):
    node, server = swarm
    server.reject_land = 'cf10'
    land_all = node.land_all

    def stall_descent():
        server.descent_floor['cf10'] = server.drones['cf10']['initial'][2] + 0.08
        return land_all()

    monkeypatch.setattr(node, 'land_all', stall_descent)
    with pytest.raises(RuntimeError, match='all drones touchdown'):
        node.run()
    assert server.drones['cf10']['position'][2] == pytest.approx(server.descent_floor['cf10'])
    assert not any(name == 'cf10' and command == 'zero' for name, command, _, _ in server.events)
    assert server.drones['cf10']['armed']
    assert not server.drones['cf2']['armed']
    assert node.drones[1].takeoff_requested


@pytest.mark.parametrize('swarm', ['uneven_ground'], indirect=True)
def test_velocity_landing_reaches_each_measured_ground_despite_different_floor_heights(swarm):
    node, server = swarm
    node.run()
    assert not any(command == 'land' for _, command, _, _ in server.events)
    assert all(0 <= server.stop_positions[name][2] - drone['initial'][2] <= node.landing_stop_height
               for name, drone in server.drones.items())
    assert all(drone.phase == 'landed' for drone in node.drones)


def test_missing_velocity_subscriber_blocks_arming(swarm):
    node, server = swarm
    server.destroy_subscription(server.velocity_subscriptions['cf10'])
    node.preflight_timeout = 0.8
    with pytest.raises(RuntimeError, match='cmd_velocity_world subscriber'):
        node.run()
    assert not server.events


def test_no_velocity_commands_until_every_motor_spinup_reports_can_fly(swarm):
    node, server = swarm
    server.arming_delay['cf10'] = 0.15
    node.run()
    first_velocity_at = min(at for _, command, _, at in server.events if command == 'velocity')
    assert first_velocity_at >= server.drones['cf10']['ready_at']
    assert all(drone.phase == 'landed' for drone in node.drones)


def test_stalled_velocity_stream_hands_all_active_drones_to_onboard_landing(swarm):
    node, server = swarm

    def pause_control_once():
        if node.height_trajectory is not None:
            timer.cancel()
            time.sleep(0.18)

    timer = node.create_timer(0.03, pause_control_once)
    try:
        with pytest.raises(RuntimeError, match='Velocity command stream stalled'):
            node.run()
    finally:
        node.destroy_timer(timer)
    assert {name for name, command, _, _ in server.events if command == 'land'} == {'cf2', 'cf10'}
    last_velocity_at = max(at for _, command, _, at in server.events if command == 'velocity')
    first_land_at = min(at for _, command, _, at in server.events if command == 'land')
    assert last_velocity_at < first_land_at
    assert all(not drone['armed'] for drone in server.drones.values())


def test_velocity_feedback_compensates_for_different_drone_responses(swarm, monkeypatch):
    node, server = swarm
    server.velocity_gain['cf10'] = 0.65
    server.velocity_tau['cf10'] = 0.06
    observed = {}
    land_all = node.land_all

    def begin_descent():
        observed['descent_at'] = time.monotonic()
        return land_all()

    monkeypatch.setattr(node, 'land_all', begin_descent)
    node.run()
    commands = [(name, message, at) for name, command, message, at in server.events
                if command == 'velocity']
    first_command_at = min(at for _, _, at in commands)
    assert observed['descent_at'] - first_command_at > node.takeoff_duration + 0.10
    assert set(server.height_arrivals) == {'cf2', 'cf10'}
    paired = {}
    for name, message, _ in commands:
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        paired.setdefault(stamp, {})[name] = message.vel.z
    assert any(abs(cycle['cf2'] - cycle['cf10']) > 0.1 for cycle in paired.values()
               if set(cycle) == {'cf2', 'cf10'})
    assert all(drone.phase == 'landed' for drone in node.drones)


def test_velocity_feedback_returns_xy_after_a_horizontal_disturbance(swarm):
    node, server = swarm
    server.xy_disturbance['cf10'] = [0.08, -0.05]
    node.run()
    horizontal_commands = [message for name, command, message, _ in server.events
                           if name == 'cf10' and command == 'velocity']
    assert any(message.vel.x < -0.01 and message.vel.y > 0.01
               for message in horizontal_commands)
    assert all(np.hypot(message.vel.x, message.vel.y) <= node.max_horizontal_speed + 1e-6
               for message in horizontal_commands)
    final = server.drones['cf10']
    assert np.linalg.norm(np.array(final['position'][:2]) - final['initial'][:2]) < 0.01


@pytest.mark.parametrize('swarm,expected_rate', [('default_timing', 25.0), ('fifteen_hz', 15.0)],
                         indirect=['swarm'])
def test_velocity_control_reaches_flight_height_and_ground_at_configured_rate_and_gains(
        swarm, expected_rate):
    node, server = swarm
    node.run()
    assert node.control_rate_hz == expected_rate
    assert set(server.height_arrivals) == {'cf2', 'cf10'}
    commands = [message for _, command, message, _ in server.events if command == 'velocity']
    assert max(abs(message.vel.z) for message in commands) <= 0.60 + 1e-6
    assert not server.landing_positions
    assert all(0 <= server.stop_positions[name][2] - drone['initial'][2] <= node.landing_stop_height
               for name, drone in server.drones.items())
    assert all(drone.phase == 'landed' for drone in node.drones)


@pytest.mark.parametrize('rate,gap,expected', [
    (15.0, 1.0 / 15.0, 'monitor reached'),
    (0.5, 2.0, 'monitor reached'),
    (0.5, 7.0, 'Velocity command stream stalled'),
    (200.0, 0.01, 'monitor reached'),
    (50.0, 0.2, 'Velocity command stream stalled'),
])
def test_velocity_stream_watchdog_accounts_for_configured_command_period(rate, gap, expected):
    def monitor():
        raise RuntimeError('monitor reached')

    node = SimpleNamespace(
        drones=[], height_trajectory=(0.0, 0.5, 3.0), stop_requested=False,
        control_rate_hz=rate, last_velocity_command=time.monotonic() - gap,
        CONTROL_GAP_TIMEOUT=SwarmTakeoffLand.CONTROL_GAP_TIMEOUT, monitor=monitor)
    with pytest.raises(RuntimeError, match=expected):
        SwarmTakeoffLand.publish_velocity_setpoints(node)


@pytest.mark.parametrize('swarm', ['default_timing', 'configured_landing'], indirect=True)
def test_landing_remains_smooth_and_reaches_ground_with_lag_and_near_ground_velocity_bias(
        swarm, monkeypatch):
    node, server = swarm
    server.velocity_tau['cf10'] = 0.12
    # Model an upward bias which would stall the former fixed -0.05 m/s
    # approach above the floor. This is a regression scenario, not a firmware model.
    server.near_ground_velocity_bias['cf10'] = (0.15, 0.10)
    descent, paces = {}, []
    land_all = node.land_all

    def begin_descent():
        descent['at'] = time.monotonic()
        return land_all()

    def record_pace():
        if any(drone.phase == 'velocity_descending' for drone in node.drones):
            paces.append(node.progress_scale)

    monkeypatch.setattr(node, 'land_all', begin_descent)
    timer = node.create_timer(0.04, record_pace)
    try:
        node.run()
    finally:
        node.destroy_timer(timer)
    assert paces and all(pace == 1.0 for pace in paces)
    assert not server.landing_positions
    for name, drone in server.drones.items():
        commands = [message for n, command, message, at in server.events
                    if n == name and command == 'velocity' and at >= descent['at']]
        for previous, current in zip(commands, commands[1:]):
            dt = ((current.header.stamp.sec - previous.header.stamp.sec)
                  + (current.header.stamp.nanosec - previous.header.stamp.nanosec) * 1e-9)
            # Allow timestamp jitter between the controller clock and header stamping.
            assert abs(current.vel.z - previous.vel.z) <= node.landing_max_acceleration * dt + 0.003
        assert 0 <= server.stop_positions[name][2] - drone['initial'][2] <= node.landing_stop_height
        assert drone['position'][2] == pytest.approx(drone['initial'][2])
    assert all(drone.phase == 'landed' for drone in node.drones)


def test_stationary_hover_two_centimeters_above_ground_is_not_touchdown(swarm):
    node, server = swarm
    node.preflight()
    for drone in node.drones:
        server.drones[drone.spec.name]['position'][2] = drone.ground_z + 0.019
    node.wait(0.05, monitor=False)
    assert all(not node.touchdown(drone, at_ground=True) for drone in node.drones)


def test_cutoff_without_actual_touchdown_does_not_disarm_or_restart_landing(swarm, monkeypatch):
    node, server = swarm
    land_all = node.land_all

    def obstruct_touchdown():
        server.descent_floor['cf10'] = server.drones['cf10']['initial'][2] + 0.02
        return land_all()

    monkeypatch.setattr(node, 'land_all', obstruct_touchdown)
    with pytest.raises(RuntimeError, match='all drones touchdown'):
        node.run()
    assert node.drones[1].landing_cutoff
    assert not node.drones[1].touchdown_confirmed
    assert server.drones['cf10']['armed']
    assert not any(name == 'cf10' and command == 'land'
                   for name, command, _, _ in server.events)
    assert not server.drones['cf2']['armed']


@pytest.mark.parametrize('swarm', ['four_default_timing'], indirect=True)
def test_small_velocity_tracking_bias_does_not_trap_four_drones_near_the_ground(swarm):
    node, server = swarm
    # Model modest persistent velocity tracking errors. With the old 3 cm
    # trajectory pause and P-only correction, the common reference freezes low.
    # This represents a nonideal response, not a measured firmware fault model.
    server.velocity_bias.update(cf9=-0.08, cf10=-0.04, cf11=-0.05, cf12=-0.05)
    node.run()
    assert set(server.height_arrivals) == {'cf9', 'cf10', 'cf11', 'cf12'}
    assert not server.landing_positions
    assert all(0 <= server.stop_positions[name][2] - drone['initial'][2] <= node.landing_stop_height
               for name, drone in server.drones.items())
    assert all(drone.phase == 'landed' for drone in node.drones)
    assert {name for name, _, _, _ in server.events} == set(server.drones)


@pytest.mark.parametrize('swarm', [10], indirect=True)
def test_ten_drone_swarm_keeps_feedback_fresh_through_the_complete_mission(swarm):
    node, server = swarm
    node.run()
    expected = [f'cf{number}' for number in range(11, 21)]
    velocities = {name for name, command, _, _ in server.events if command == 'velocity'}
    stops = [next((name, at) for n, command, _, at in server.events
                  if n == name and command == 'zero') for name in expected]
    assert not server.landing_positions
    assert velocities == {name for name, _ in stops} == set(expected)
    assert all(0 <= server.stop_positions[name][2] - drone['initial'][2] <= node.landing_stop_height
               for name, drone in server.drones.items())
    assert all(drone.phase == 'landed' for drone in node.drones)


def test_preflight_passes_before_waiting_for_enter_with_live_positions(swarm, monkeypatch):
    node, server = swarm
    observed = {}
    # Waiting longer than the preflight timeout must not expire a passed check.
    node.preflight_timeout = 1.0
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd, 'rb', buffering=0) as keyboard:
        def press_enter():
            observed['events'] = list(server.events)
            observed['markers'] = list(server.markers)
            observed['samples'] = [len(drone.window.samples) for drone in node.drones]
            observed['pressed_at'] = time.monotonic()
            os.write(write_fd, b'\n')
            timer.cancel()

        def wait_after_preflight():
            nonlocal timer
            observed['preflight_passed'] = node.monitor_enabled
            timer = node.create_timer(1.2, press_enter)
            SwarmTakeoffLand.wait_for_enter(node, input_stream=keyboard)

        timer = None
        monkeypatch.setattr(node, 'wait_for_enter', wait_after_preflight)
        try:
            node.run()
        finally:
            if timer is not None:
                node.destroy_timer(timer)
            os.close(write_fd)
    assert observed['preflight_passed']
    assert observed['events'] == []
    assert observed['markers']
    assert all(count >= 10 for count in observed['samples'])
    assert any(marker.action == marker.ADD and marker.ns == 'swarm_positions'
               for marker in observed['markers'][-1].markers)
    first_arm_at = next(at for _, command, _, at in server.events if command == 'arm')
    assert first_arm_at >= observed['pressed_at']
    assert all(drone.phase == 'landed' for drone in node.drones)


def test_closing_keyboard_input_after_preflight_does_not_start_flight(swarm, monkeypatch):
    node, server = swarm
    read_fd, write_fd = os.pipe()
    os.close(write_fd)
    with os.fdopen(read_fd, 'rb', buffering=0) as keyboard:
        monkeypatch.setattr(
            node, 'wait_for_enter',
            lambda: SwarmTakeoffLand.wait_for_enter(node, input_stream=keyboard))
        with pytest.raises(RuntimeError, match='Keyboard input closed'):
            node.run()
    assert not server.events
    assert node.monitor_enabled
    assert all(drone.window.samples for drone in node.drones)


def test_cancel_during_preview_sends_no_commands(swarm, monkeypatch):
    node, server = swarm
    observed = {}
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd, 'rb', buffering=0) as keyboard:
        def wait_after_preflight():
            nonlocal timer
            observed['preflight_passed'] = node.monitor_enabled
            timer = node.create_timer(0.15, lambda: setattr(node, 'stop_requested', True))
            SwarmTakeoffLand.wait_for_enter(node, input_stream=keyboard)

        timer = None
        monkeypatch.setattr(node, 'wait_for_enter', wait_after_preflight)
        try:
            with pytest.raises(InterruptedError):
                node.run()
        finally:
            if timer is not None:
                node.destroy_timer(timer)
            os.close(write_fd)
    assert observed['preflight_passed']
    assert not server.events


def test_readiness_lost_while_waiting_for_enter_aborts_without_commands(swarm, monkeypatch):
    node, server = swarm
    observed = {}
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd, 'rb', buffering=0) as keyboard:
        def wait_after_preflight():
            observed['preflight_passed'] = node.monitor_enabled
            server.drop_state = 'cf10'
            SwarmTakeoffLand.wait_for_enter(node, input_stream=keyboard)

        monkeypatch.setattr(node, 'wait_for_enter', wait_after_preflight)
        try:
            with pytest.raises(RuntimeError, match='cf10.*stale'):
                node.run()
        finally:
            os.close(write_fd)
    assert observed['preflight_passed']
    assert not server.events


@pytest.mark.parametrize('reason', ['auto_arm', 'state_history'])
def test_ground_readiness_recovers_and_requires_a_new_enter(swarm, monkeypatch, reason):
    node, server = swarm
    observed, timers = {}, []
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd, 'rb', buffering=0) as keyboard:
        def wait_after_preflight():
            if reason == 'auto_arm':
                # Exact flags from the reported cf4 readiness transition.
                server.supervisor_override['cf10'] = 0x0206
            else:
                node.drones[0].window.clear()
            node.wait(0.08, monitor=False)
            observed['early_enter'] = time.monotonic()
            os.write(write_fd, b'\n')

            def restore_readiness():
                server.supervisor_override.pop('cf10', None)
                observed['restored_at'] = time.monotonic()
                timers[0].cancel()

            def press_new_enter():
                observed['events_before_enter'] = list(server.events)
                observed['phases_before_enter'] = [drone.phase for drone in node.drones]
                observed['window_spans'] = [
                    drone.window.samples[-1].received_at - drone.window.samples[0].received_at
                    for drone in node.drones]
                observed['new_enter'] = time.monotonic()
                os.write(write_fd, b'\n')
                timers[1].cancel()

            timers.append(node.create_timer(0.10, restore_readiness))
            # Wait past restoration plus the fixture's 0.25 s stable window.
            timers.append(node.create_timer(0.65, press_new_enter))
            SwarmTakeoffLand.wait_for_enter(node, input_stream=keyboard)

        monkeypatch.setattr(node, 'wait_for_enter', wait_after_preflight)
        try:
            node.run()
        finally:
            for timer in timers:
                node.destroy_timer(timer)
            os.close(write_fd)
    assert observed['events_before_enter'] == []
    assert set(observed['phases_before_enter']) == {'ground'}
    assert all(span >= node.preflight_window for span in observed['window_spans'])
    first_arm = min(at for _, command, _, at in server.events if command == 'arm')
    assert first_arm >= observed['new_enter'] > observed['restored_at'] > observed['early_enter']
    assert all(drone.phase == 'landed' for drone in node.drones)


@pytest.mark.parametrize('outcome', ['timeout', 'cancel'])
def test_persistent_ground_readiness_pause_never_arms(swarm, outcome):
    node, server = swarm
    node.preflight()
    server.supervisor_override['cf10'] = 0x0206
    node.wait(0.08, monitor=False)
    node.preflight_timeout = 0.4
    timer = (node.create_timer(0.15, lambda: setattr(node, 'stop_requested', True))
             if outcome == 'cancel' else None)
    read_fd, write_fd = os.pipe()
    try:
        with os.fdopen(read_fd, 'rb', buffering=0) as keyboard:
            os.write(write_fd, b'\n')  # A blocked Enter must never be queued for flight.
            expected = InterruptedError if outcome == 'cancel' else RuntimeError
            match = 'interrupted' if outcome == 'cancel' else 'Ground readiness did not recover'
            with pytest.raises(expected, match=match):
                SwarmTakeoffLand.wait_for_enter(node, input_stream=keyboard)
    finally:
        if timer is not None:
            node.destroy_timer(timer)
        os.close(write_fd)
    assert not server.events
    assert all(drone.phase == 'ground' for drone in node.drones)


@pytest.mark.parametrize('info', [0x0206, 0x0204])
def test_ground_readiness_pause_retains_fresh_stationary_history(swarm, info):
    node, server = swarm
    node.preflight()
    server.supervisor_override['cf10'] = info
    node.wait(0.08, monitor=False)
    deadline = time.monotonic() + node.preflight_window + 0.1
    while time.monotonic() < deadline:
        node.pump(monitor=False)
        with pytest.raises(GroundReadinessPending, match='cf10: firmware readiness pending'):
            node.monitor()
    drone = next(drone for drone in node.drones if drone.spec.name == 'cf10')
    assert drone.window.samples[-1].received_at - drone.window.samples[0].received_at >= node.preflight_window
    assert len(drone.window.samples) >= drone.window.min_samples
    assert not server.events
    # Fresh ready feedback should immediately reuse the continuous, stable
    # history. It must not require another full window after the transition.
    server.supervisor_override.pop('cf10')
    node.wait(0.08, monitor=False)
    node.monitor()
    assert not server.events


@pytest.mark.parametrize('fault,detail', [
    (Supervisor.LOCKED, 'locked'), (Supervisor.CRASHED, 'crash'),
    (Supervisor.TUMBLED, 'tumbled'), (Supervisor.DECK_FAULT, 'deck fault'),
])
def test_ground_readiness_pause_does_not_hide_another_drone_fault(swarm, fault, detail):
    node, server = swarm
    node.preflight()
    # cf2 is checked first: its temporary pause must not hide cf10's real fault.
    server.supervisor_override.update(cf2=0x0206, cf10=fault)
    node.wait(0.08, monitor=False)
    read_fd, write_fd = os.pipe()
    try:
        with os.fdopen(read_fd, 'rb', buffering=0) as keyboard:
            with pytest.raises(RuntimeError, match=f'cf10:.*{detail}'):
                SwarmTakeoffLand.wait_for_enter(node, input_stream=keyboard)
    finally:
        os.close(write_fd)
    assert not server.events
