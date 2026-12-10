"""Run complete flight sequences against simulated drones over ROS, without radio.

From the crazyflie_control package directory, run:
    pytest -q test/test_swarm_flight.py
Source the ROS/workspace environment first. The fixture starts a small simulated
plant that responds to arming/landing services and publishes estimated states.
Missions take off, hover or follow paths, land, and disarm in this simulation.
Tests also inject failures/interruption and check recovery and firmware restore.
They return pass/fail assertions; no Crazyflie radio backend is started.

The flight fixture uses localhost-only ROS domain 97, remaps endpoints to a unique
namespace, and creates a temporary inventory. Its FlightOptions use a 0.12 m
climb, 1 s phases, and 50 Hz updates to shorten runs; these are test settings,
not defaults for physical flights. Use -k <test_name_fragment> to select a case.
"""

from dataclasses import replace
from functools import partial
import math
import threading
import time
import uuid

import numpy as np
import pytest
import rclpy
import yaml
from crazyflie_interfaces.msg import LogDataGeneric, VelocityWorld
from crazyflie_interfaces.srv import Arm, Land, NotifySetpointsStop
from geometry_msgs.msg import Twist
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
from rcl_interfaces.msg import ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from crazyflie_control.lib.configuration import RATE_PARAMETERS
from crazyflie_control.connection_benchmark import ConnectionBenchmark
from crazyflie_control.lib.flight_control import (
    BodyRateCommand, BodyRatePIDController, Controller, TargetState, VelocityPDController, smooth_line, quaternion,
)
from crazyflie_control.lib.state_estimate import StateEstimateUnavailable
from crazyflie_control.swarm_body_rate_thrust_control import SwarmBodyRateThrustControl
from crazyflie_control.swarm_cbf_velocity_control import SwarmCBFVelocityControl
from crazyflie_control.lib.swarm_flight import FlightOptions, SwarmFlightBase
from crazyflie_control.swarm_takeoff_hover_land import SwarmTakeoffHoverLand
from crazyflie_control.swarm_velocity_control import SwarmVelocityControl
from crazyflie_control.lib.supervisor import SupervisorReader as Supervisor


class Plant(Node):
    def __init__(self, specs):
        super().__init__('flight_test_plant')
        self.drones, self.events, self.values = {}, [], {}
        self.disabled_commands = []
        self.drop_state = self.reject_arm = None
        self.backend = 'cpp'
        self.obstacles = {}
        self.poses_publisher = self.create_publisher(NamedPoseArray, '/poses', 1)
        for name, position in specs.items():
            self.drones[name] = dict(
                position=np.array(position, dtype=float), ground=position[2],
                velocity=np.zeros(3), attitude=np.zeros(3), armed=False,
                command=None, state_pub=self.create_publisher(
                    LogDataGeneric, f'/{name}/state_estimate', 1),
                supervisor_pub=self.create_publisher(LogDataGeneric, f'/{name}/supervisor', 1))
            for key, value in RATE_PARAMETERS.items():
                self.values[f'{name}.params.{key}'] = 1 if 'stabMode' in key else value
            self.values[f'{name}.params.led.bitmask'] = 0
            self.values[f'{name}.params.posCtlPid.thrustBase'] = 36000
            self.values[f'{name}.params.posCtlPid.thrustMin'] = 20000
            self.create_subscription(VelocityWorld, f'/{name}/cmd_velocity_world',
                                     partial(self.command, name, 'velocity'), 1)
            self.create_subscription(Twist, f'/{name}/cmd_vel_legacy',
                                     partial(self.command, name, 'body_rate'), 1)
            for kind, suffix in [(Arm, 'arm'), (Land, 'land'), (NotifySetpointsStop, 'notify_setpoints_stop')]:
                self.create_service(kind, f'/{name}/{suffix}', partial(self.service, name, suffix))
        self.create_subscription(VelocityWorld, '/cf3/cmd_velocity_world', self.disabled_commands.append, 1)
        self.create_subscription(Twist, '/cf3/cmd_vel_legacy', self.disabled_commands.append, 1)
        self.original = self.values.copy()
        self.create_service(GetParameters, '/crazyflie_server/get_parameters', self.get_values)
        self.create_service(SetParameters, '/crazyflie_server/set_parameters', self.set_values)
        self.last_tick = time.monotonic()
        self.create_timer(0.01, self.tick)

    def get_values(self, request, response):
        if request.names == ['control_backend']:
            response.values = [ParameterValue(type=4, string_value=self.backend)]
        else:
            response.values = [ParameterValue(type=2, integer_value=self.values[name]) for name in request.names]
        return response

    def set_values(self, request, response):
        for p in request.parameters:
            self.values[p.name] = p.value.integer_value
            if p.name.endswith('.led.bitmask'):
                self.events.append((p.name, 'led', p.value.integer_value))
        response.results = [SetParametersResult(successful=True) for _ in request.parameters]
        return response

    def command(self, name, mode, message):
        drone = self.drones[name]
        if mode == 'body_rate' and message.linear.z == 0:
            drone['command'] = None
        else:
            drone['command'] = mode, message
        self.events.append((name, mode, message))

    def service(self, name, suffix, request, response):
        drone = self.drones[name]
        self.events.append((name, suffix, request))
        if suffix == 'arm' and not (request.arm and self.reject_arm == name):
            drone['armed'] = request.arm
        if suffix == 'notify_setpoints_stop':
            drone['command'] = None
        if suffix == 'land':
            drone['position'][2] = request.height
            drone['velocity'][:] = 0
            drone['command'] = None
        return response

    def tick(self):
        now = time.monotonic()
        dt, self.last_tick = min(now - self.last_tick, 0.03), now
        for name, d in self.drones.items():
            command = d['command'] if d['armed'] else None
            if command is not None and command[0] == 'velocity':
                m = command[1]
                d['velocity'] = np.array([m.vel.x, m.vel.y, m.vel.z])
                d['attitude'][2] += math.radians(m.yaw_rate) * dt
            else:
                acceleration = np.array([0., 0., -9.81])
                if command is not None:
                    m = command[1]
                    rates = np.deg2rad([m.linear.y, m.linear.x, -m.angular.z])
                    d['attitude'] += rates * dt
                    roll, pitch, yaw = d['attitude']
                    ax, ay = 9.81 * math.tan(pitch), -9.81 * math.tan(roll)
                    acceleration = np.array([
                        ax * math.cos(yaw) - ay * math.sin(yaw),
                        ax * math.sin(yaw) + ay * math.cos(yaw),
                        9.81 * (m.linear.z / self.values[f'{name}.params.posCtlPid.thrustBase']
                                * math.cos(roll) * math.cos(pitch) - 1)])
                d['velocity'] += (acceleration - 0.3 * d['velocity']) * dt
            d['position'] += d['velocity'] * dt
            if d['position'][2] < d['ground']:
                d['position'][2], d['velocity'][2] = d['ground'], max(0, d['velocity'][2])
            flying = d['position'][2] > d['ground'] + 0.005
            info = Supervisor.ARMED | Supervisor.CAN_FLY if d['armed'] else Supervisor.CAN_ARM
            if flying:
                info |= Supervisor.FLYING
            stamp = int(now * 1000) % (1 << 24)
            d['supervisor_pub'].publish(LogDataGeneric(timestamp=stamp, values=[float(info)]))
            if self.drop_state == name:
                continue
            q = quaternion(d['attitude'])
            largest = int(np.argmax(np.abs(q)))
            negate = q[largest] < 0
            packed = largest
            for i, component in enumerate(q):
                if i != largest:
                    sign = (component < 0) != negate
                    magnitude = int(511 * abs(component) * math.sqrt(2) + 0.5)
                    packed = (packed << 10) | (int(sign) << 9) | magnitude
            values = [*np.rint(d['position'] * 1000), packed & 65535, packed >> 16,
                      *np.rint(d['velocity'] * 1000), 0, 0, 0]
            message = LogDataGeneric(timestamp=stamp, values=[float(v) for v in values])
            message.header.frame_id = 'mocap'
            d['state_pub'].publish(message)
        poses = []
        positions = {name: d['position'] for name, d in self.drones.items()} | self.obstacles
        for name, position in positions.items():
            pose = NamedPose(name=name)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, position)
            poses.append(pose)
        message = NamedPoseArray(poses=poses)
        message.header.frame_id = 'mocap'
        message.header.stamp = self.get_clock().now().to_msg()
        self.poses_publisher.publish(message)


@pytest.fixture
def flight(monkeypatch, tmp_path, request):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    specs = getattr(request, 'param', {'cf2': [-0.3, 0, 0.1], 'cf10': [0.3, 0, 0.2]})
    inventory = {'robots': {name: dict(enabled=True, initial_position=position,
                                      uri=f'radio://0/20/2M/E7E7E7E7{int(name[2:]):02X}')
                             for name, position in specs.items()}}
    inventory['robots']['cf3'] = {'enabled': False}
    path = tmp_path / 'inventory.yaml'
    path.write_text(yaml.safe_dump(inventory))
    namespace = '/swarm_flight_test_' + uuid.uuid4().hex
    topics = ['/crazyflie_server/get_parameters', '/crazyflie_server/set_parameters', '/poses']
    for name in [*specs, 'cf3']:
        topics += [f'/{name}/{suffix}' for suffix in (
            'cmd_velocity_world', 'cmd_vel_legacy', 'state_estimate', 'supervisor',
            'arm', 'land', 'notify_setpoints_stop')]
    args = ['--ros-args']
    for topic in topics:
        args += ['-r', f'{topic}:={namespace}{topic}']
    rclpy.init(args=args, domain_id=97)
    server = Plant(specs)
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    nodes = []

    def create(mode='velocity', cls=SwarmFlightBase, **kwargs):
        options = FlightOptions(takeoff_height=0.12, takeoff_duration=1.0, land_duration=1.0,
                                tracking_duration=1.0, control_rate_hz=50.,
                                phase_timeout=3., service_timeout=1.)
        node = cls(command_mode=mode, options=options, crazyflies_yaml_file=path, **kwargs)
        node.PREFLIGHT_TIMEOUT = 2.
        node.MOTOR_STOP_MIN_DURATION, node.MOTOR_STOP_TIMEOUT = 0.2, 1.0
        nodes.append(node)
        return node

    try:
        yield create, server
    finally:
        for node in nodes:
            node.destroy_node()
        executor.shutdown()
        thread.join(timeout=2)
        server.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('mode', ['velocity', 'body_rate'])
@pytest.mark.parametrize('square', [False, True])
def test_custom_controllers_run_only_during_tracking_in_both_modes(flight, mode, square):
    create, server = flight
    cls = SwarmVelocityControl if square else SwarmTakeoffHoverLand
    samples, resets = {}, []

    class Recorder(Controller):
        command_mode = mode
        required_state_fields = (*Controller.required_state_fields, 'angular_velocity')

        def __init__(self, drone, inner, purpose):
            self.key = drone.name, purpose
            self.inner = inner
            samples[self.key] = []

        def reset(self):
            resets.append(self.key)
            self.inner.reset()

        def compute(self, state, target, dt):
            samples[self.key].append((node.phase, state, target))
            assert 0 < dt < 0.15
            return self.inner.compute(state, target, dt)

    class RecordingFlight(cls):
        def _create_default_controller(self, drone):
            return Recorder(drone, super()._create_default_controller(drone), 'default')

        def create_tracking_controller(self, drone):
            return Recorder(drone, super()._create_default_controller(drone), 'tracking')

    node = create(mode, RecordingFlight, parameter_overrides=[Parameter('square_size', value=0.025)]
                  if square else None)
    node.run()
    assert sorted(resets) == [(name, purpose) for name in ('cf10', 'cf2')
                              for purpose in ('default', 'tracking')]
    assert len({id(c) for d in node.drones.values() for c in (d.default_controller, d.controller)}) == 4
    for name, drone in node.drones.items():
        records = samples[name, 'tracking']
        assert {phase for phase, _, _ in records} == {'track'}
        default_records = samples[name, 'default']
        assert {phase for phase, _, _ in default_records} == {'takeoff', 'land'}
        tracking_targets = [target for _, _, target in records]
        expected_height = node.drones[name].ground_state.position[2] + node.options.takeoff_height
        assert all(target.position[2] == pytest.approx(expected_height) for target in tracking_targets)
        positions = np.array([target.position for target in tracking_targets])
        if square:
            assert np.ptp(positions[:, 0]) > 0.02 and np.ptp(positions[:, 1]) > 0.02
        else:
            np.testing.assert_allclose(np.ptp(positions, axis=0), 0)
        assert all(state.angular_velocity_source == 'stateEstimateZ' for _, state, _ in records)
        assert not drone.airborne and not drone.arm_requested
        arms = [request.arm for n, kind, request in server.events if n == name and kind == 'arm']
        assert arms == [True, False]
        assert [v for n, kind, v in server.events if n == f'{name}.params.led.bitmask'
                and kind == 'led'] == [0xbf, 0]
        disarm = next(i for i, (n, kind, request) in enumerate(server.events)
                      if n == name and kind == 'arm' and not request.arm)
        led_off = next(i for i, (n, kind, value) in enumerate(server.events)
                       if n == f'{name}.params.led.bitmask' and kind == 'led' and value == 0)
        assert disarm < led_off
    assert server.values == server.original
    assert not server.disabled_commands
    assert not any(kind in ('land', 'notify_setpoints_stop') for _, kind, _ in server.events)
    if mode == 'body_rate':
        assert not any(kind == 'velocity' for _, kind, _ in server.events)


@pytest.mark.parametrize('mode', ['velocity', 'body_rate'])
def test_square_example_plugs_in_existing_pd_for_velocity_tracking(flight, mode):
    create, _ = flight
    node = create(mode, SwarmVelocityControl)
    node.check()
    for drone in node.drones.values():
        if mode == 'velocity':
            assert isinstance(drone.controller, VelocityPDController)
            assert drone.controller is not drone.default_controller
        else:
            assert isinstance(drone.controller, BodyRatePIDController)
            assert drone.controller is drone.default_controller
    node._restore_parameters()


@pytest.mark.parametrize('shared', [False, True])
def test_tracking_controller_sharing_preserves_each_drones_inputs_and_default_controller(flight, shared):
    create, _ = flight
    created, resets, calls = [], [], []

    class RecordingPD(VelocityPDController):
        def reset(self):
            resets.append(self)

        def compute(self, state, target, dt):
            calls.append((self, node.phase, state, target))
            return super().compute(state, target, dt)

    class RecordingFlight(SwarmVelocityControl):
        def create_tracking_controller(self, drone):
            controller = RecordingPD()
            created.append(controller)
            return controller

    node = create(cls=RecordingFlight, share_tracking_controller=shared, square_size=0.025)
    node.run()
    assert len(created) == (1 if shared else len(node.drones))
    assert resets == created  # Each instance is reset once, including a shared one.
    assert len({id(d.default_controller) for d in node.drones.values()}) == len(node.drones)
    for drone in node.drones.values():
        assert drone.controller is not drone.default_controller
        records = [(c, phase, state) for c, phase, state, target in calls
                   if state.drone_name == drone.name]
        assert records
        assert all(c is drone.controller and phase == 'track' for c, phase, _ in records)
        assert all(np.linalg.norm(s.position[:2] - drone.ground_state.position[:2]) < 0.1
                   for _, _, s in records)
        assert not drone.airborne


def test_shared_pid_flight_uses_separate_history_and_thrust_calibration(flight):
    create, server = flight
    # The second drone needs different nominal/minimum thrust.
    for key, value in [('posCtlPid.thrustBase', 39000), ('posCtlPid.thrustMin', 21000)]:
        server.values[f'cf10.params.{key}'] = server.original[f'cf10.params.{key}'] = value
    node = create('body_rate', SwarmVelocityControl, square_size=0.025, parameter_overrides=[
        Parameter('share_tracking_controller', value=True)])
    node.run()
    assert node.share_tracking_controller
    shared = next(iter(node.drones.values())).controller
    assert set(shared.history) == set(node.drones)
    for name, drone in node.drones.items():
        assert drone.controller is shared
        assert drone.default_controller is not shared
        context = shared.history[name]
        assert context.parameters.thrust_base == server.original[f'{name}.params.posCtlPid.thrustBase']
        assert context.parameters.thrust_min == server.original[f'{name}.params.posCtlPid.thrustMin']
        assert context._pid is not drone.default_controller.history[name]._pid
        assert not drone.airborne and not drone.arm_requested
    assert shared.history['cf2'] is not shared.history['cf10']
    assert node.phase == 'landed'
    assert not any(kind in ('land', 'notify_setpoints_stop') for _, kind, _ in server.events)
    assert server.values == server.original


@pytest.mark.parametrize('flight', [{'cf2': [-0.3, 0, 0.1], 'cf11': [0.3, 0, 0.2]}],
                         indirect=True, ids=['mixed_ids'])
@pytest.mark.parametrize('shared', [False, True])
def test_body_rate_example_flies_the_same_square_for_all_ids(flight, shared):
    create, server = flight
    node = create('body_rate', SwarmBodyRateThrustControl,
                  share_tracking_controller=shared, square_size=0.025)
    original_trajectory, samples = node.trajectory, []

    def record(t, states):
        targets = original_trajectory(t, states)
        samples.append((states, targets))
        return targets

    node.trajectory = record
    node.run()
    assert node.phase == 'landed' and samples
    assert len({id(d.controller) for d in node.drones.values()}) == (1 if shared else 2)
    for name, drone in node.drones.items():
        start = node.path_start[name]
        np.testing.assert_allclose(start.position, samples[0][0][name].position)
        positions = np.array([targets[name].position for _, targets in samples])
        assert np.ptp(positions[:, 0]) > 0.02
        assert np.ptp(positions[:, 1]) > 0.02
        reference_name = next(iter(node.drones))
        reference_positions = np.array([targets[reference_name].position for _, targets in samples])
        np.testing.assert_allclose(positions - start.position,
                                   reference_positions - node.path_start[reference_name].position,
                                   atol=1e-14)
        assert not drone.airborne and not drone.arm_requested
        assert [r.arm for n, kind, r in server.events if n == name and kind == 'arm'] == [True, False]
    assert not any(kind in ('velocity', 'land', 'notify_setpoints_stop') for _, kind, _ in server.events)
    assert server.values == server.original
    assert not server.disabled_commands


@pytest.mark.parametrize('shared', [False, True])
def test_cbf_flight_shares_one_filter_and_filters_external_obstacles_and_peers(flight, shared):
    create, server = flight
    server.obstacles = {'box1': [-0.15, 0, 0]}
    server.drones['cf2']['attitude'][2] = 0.4  # Fixed goals must preserve a nonzero takeoff yaw.
    goals = {'cf2': [-0.26, 0.04, 0.22], 'cf10': [0.34, 0.04, 0.32]}
    node = create(cls=SwarmCBFVelocityControl, goals=goals,
                  obstacle_names=['box1'], cbf_distance=0.1, share_tracking_controller=shared,
                  parameter_overrides=[Parameter('max_horizontal_speed', value=0.2),
                                       Parameter('goals.cf10', value=[0.35, -0.02, 0.32])])
    goals['cf10'] = [0.35, -0.02, 0.32]  # ROS overrides take precedence over Python defaults.
    original_filter, samples = node.cbf.compute, []
    original_trajectory, targets = node.trajectory, []

    def record_targets(t, states):
        result = original_trajectory(t, states)
        targets.append(result)
        return result

    def record(position, desired, obstacles):
        result = original_filter(position, desired, obstacles)
        samples.append((node.phase, position.copy(), desired.copy(), obstacles.copy(), result,
                        id(node.cbf.problem)))
        return result

    node.cbf.compute = record
    node.trajectory = record_targets
    node.run()
    assert node.phase == 'landed'
    assert len(targets) > 1
    for batch in targets:
        for name, target in batch.items():
            np.testing.assert_allclose(target.position, goals[name])
            np.testing.assert_allclose(target.velocity, 0)
            np.testing.assert_allclose(target.acceleration, 0)
            assert target.yaw == node.tracking_start[name].yaw
    assert {phase for phase, *_ in samples} == {'takeoff', 'track', 'land'}
    assert len({problem for *_, problem in samples}) == 1  # Same shared QP for every drone.
    assert len({id(d.controller) for d in node.drones.values()}) == (1 if shared else 2)
    assert any(np.linalg.norm(desired - result) > 0.01
               for _, _, desired, _, result, _ in samples)
    for _, position, _, obstacles, result, _ in samples:
        assert len(obstacles) == 2  # One external obstacle plus the other drone.
        relative = position - obstacles
        distance = np.linalg.norm(relative, axis=1)
        assert np.all((relative / distance[:, None]) @ result
                      >= -node.cbf.alpha * (distance - node.cbf.d_obs) - 1e-5)
        assert np.linalg.norm(result) <= 0.2 + 1e-6
    assert all(not d.airborne for d in node.drones.values())
    assert server.values == server.original
    assert not server.disabled_commands


def test_cbf_missing_external_obstacles_prevents_arming(flight):
    create, server = flight
    node = create(cls=SwarmCBFVelocityControl, obstacle_names=['missing_box'],
                  goals={'cf2': [-0.3, 0, 0.22], 'cf10': [0.3, 0, 0.32]})
    node.PREFLIGHT_TIMEOUT = 0.4
    with pytest.raises(RuntimeError, match='CBF obstacle poses'):
        node.run()
    assert not any(kind == 'arm' for _, kind, _ in server.events)


def test_cbf_empty_obstacle_list_allows_peer_only_filtering(flight):
    create, server = flight
    node = create(cls=SwarmCBFVelocityControl, parameter_overrides=[
        Parameter('goals.cf2', value=[-0.3, 0.0, 0.22]),
        Parameter('goals.cf10', value=[0.3, 0.0, 0.32]),
        Parameter('obstacle_names', value=[])])
    node.check()
    np.testing.assert_allclose(node.goals['cf2'], [-0.3, 0.0, 0.22])
    np.testing.assert_allclose(node.goals['cf10'], [0.3, 0.0, 0.32])
    assert not node.has_parameter('square_size')
    assert not node.obstacle_names and node._obstacles_fresh()
    assert not any(kind == 'arm' for _, kind, _ in server.events)


def test_custom_stateless_body_rate_controller_can_be_shared(flight):
    create, _ = flight
    created, resets = [], []

    class StatelessBodyController(Controller):
        command_mode = 'body_rate'

        def reset(self):
            resets.append(self)

        def compute(self, state, target, dt):
            return BodyRateCommand([0, 0, 0], 36000)

    class SharedFlight(SwarmFlightBase):
        def create_tracking_controller(self, drone):
            controller = StatelessBodyController()
            created.append(controller)
            return controller

    node = create('body_rate', SharedFlight, share_tracking_controller=True)
    node.check()  # Prepare controllers without starting a flight.
    assert len(created) == 1 and resets == created
    assert all(d.controller is created[0] for d in node.drones.values())
    assert all(d.controller is not d.default_controller for d in node.drones.values())
    node._restore_parameters()


@pytest.mark.parametrize('mode', ['velocity', 'body_rate'])
def test_tracking_can_leave_takeoff_radius_and_land_there(flight, mode):
    create, server = flight
    node = create(mode)
    node.options = replace(node.options, horizontal_radius=0.01)

    def trajectory(t, states):
        return {name: smooth_line(
            t, start, TargetState(start.position + [0.08, 0, 0]), node.options.tracking_duration)
            for name, start in node.tracking_start.items()}

    original_land = node.land

    def land_away_from_start():
        for name, state in node._checked_states().items():
            origin = node.drones[name].ground_state.position
            assert np.linalg.norm(state.position[:2] - origin[:2]) > node.options.horizontal_radius
        original_land()

    node.trajectory, node.land = trajectory, land_away_from_start
    node.run()
    assert node.phase == 'landed'
    assert all(not drone.airborne for drone in node.drones.values())
    assert not any(kind in ('land', 'notify_setpoints_stop') for _, kind, _ in server.events)


def test_arming_failure_never_sends_flight_commands(flight):
    create, server = flight
    node = create()
    node.options = replace(node.options, phase_timeout=0.15)
    server.reject_arm = 'cf10'
    with pytest.raises(RuntimeError, match='arming confirmation'):
        node.run()
    assert not any(kind == 'velocity' for _, kind, _ in server.events)
    assert not any(d.airborne for d in node.drones.values())
    assert not any(d.arm_requested for d in node.drones.values())


def test_controller_mode_mismatch_is_rejected_before_arming(flight):
    create, server = flight

    class MismatchedFlight(SwarmFlightBase):
        def create_tracking_controller(self, drone):
            return BodyRatePIDController(36000, 20000)

    node = create(cls=MismatchedFlight)
    with pytest.raises(ValueError, match='command_mode mismatch'):
        node.run()
    assert not any(kind == 'arm' for _, kind, _ in server.events)


@pytest.mark.parametrize('mode', ['velocity', 'body_rate'])
def test_interruption_requests_all_landings_and_restores_firmware(flight, mode):
    create, server = flight
    node = create(mode)
    original_track = node.track

    def interrupt():
        original_track()
        node.stop_requested = True

    node.track = interrupt
    with pytest.raises(InterruptedError):
        node.run()
    for name, drone in node.drones.items():
        assert any(n == name and kind == 'land' for n, kind, _ in server.events)
        assert not drone.airborne and not drone.arm_requested
        led_values = [v for n, kind, v in server.events
                      if n == f'{name}.params.led.bitmask' and kind == 'led']
        assert led_values[0] == 0xbf and led_values[-1] == 0
        land = next(i for i, (n, kind, _) in enumerate(server.events) if n == name and kind == 'land')
        led_off = next(i for i, (n, kind, value) in enumerate(server.events)
                       if n == f'{name}.params.led.bitmask' and kind == 'led' and value == 0)
        assert land < led_off
    assert server.values == server.original


def test_missing_state_uses_onboard_landing_without_false_touchdown(flight):
    create, server = flight
    node = create('body_rate')
    original_track = node.track

    def lose_state():
        server.drop_state = 'cf2'
        node.options = replace(node.options, phase_timeout=0.3, land_duration=0.1)
        original_track()

    node.track = lose_state
    with pytest.raises(StateEstimateUnavailable):
        node.run()
    assert any(n == 'cf2' and kind == 'land' for n, kind, _ in server.events)
    assert node.drones['cf2'].airborne  # Unconfirmed, even though the mock landed.
    assert node.drones['cf2'].original_parameters  # No in-air mode restore.
    assert not node.drones['cf10'].airborne
    assert server.values['cf2.params.led.bitmask'] == 0xbf  # Landing is unconfirmed.
    assert server.values['cf10.params.led.bitmask'] == 0


def test_armed_connection_bench_arms_before_velocity_and_stops_before_disarming(flight):
    # Migrate the bench lifecycle check from the retired swarm mission fixture.
    create, server = flight
    inventory_node = create()
    bench = ConnectionBenchmark(parameter_overrides=[
        Parameter('crazyflies_yaml_file', value=inventory_node.get_parameter('crazyflies_yaml_file').value),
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
        events = [(kind, message) for n, kind, message in server.events if n == name]
        armed = next(i for i, (kind, message) in enumerate(events) if kind == 'arm' and message.arm)
        velocity = [(i, message) for i, (kind, message) in enumerate(events) if kind == 'velocity']
        assert velocity and all(i > armed for i, _ in velocity)
        assert all((message.vel.x, message.vel.y, message.vel.z, message.yaw_rate) == (0, 0, 0, 0)
                   for _, message in velocity)
        stopped = next(i for i, (kind, message) in enumerate(events)
                       if kind == 'body_rate' and message.linear.z == 0)
        disarmed = next(i for i, (kind, message) in enumerate(events) if kind == 'arm' and not message.arm)
        assert max(i for i, _ in velocity) < stopped < disarmed
        assert not server.drones[name]['armed']
