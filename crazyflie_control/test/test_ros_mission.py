"""Exercise actual DDS topics/services against a mock, never a radio backend.

The test context uses a private domain and localhost-only DDS discovery.
"""

import threading
import time
import uuid

import numpy as np
import pytest
import rclpy
from rcl_interfaces.msg import ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from crazyflie_interfaces.msg import LogDataGeneric, VelocityWorld
from crazyflie_interfaces.srv import Arm, GoTo, Land, NotifySetpointsStop, Takeoff
from geometry_msgs.msg import Twist
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
from std_srvs.srv import Empty

from crazyflie_control.configuration import RATE_PARAMETERS
from crazyflie_control.state_estimate import StateEstimateReader
from crazyflie_control.supervisor import SupervisorReader


class MockServer(Node):
    def __init__(self):
        super().__init__('mock_server')
        self.values = {'posCtlPid.thrustBase': 36000, 'posCtlPid.thrustMin': 20000}
        self.values.update({key: (1 if 'stabMode' in key else value)
                            for key, value in RATE_PARAMETERS.items()})
        self.original = dict(self.values)
        self.backend = 'cpp'
        self.commands, self.arms, self.writes, self.events = [], [], [], []
        self.trajectory_requests, self.velocity_commands = [], []
        self.started = None
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.z = 0.3  # nonzero mocap ground tests relative altitude and fallback target
        self.thrust_seen = False
        self.fail_state = False
        self._state_failed = False
        self.reject_settings = False
        self.publish_supervisor = True
        self.supervisor_override = None
        self.auto_arm = False
        self.armed = False
        self.reject_arm = False
        self.locked = self.watchdog_warning = False
        self.flying_hysteresis = 0.15
        self.last_thrust_at = self.last_command_at = None
        self.disarmed_while_flying = False
        self.log = self.create_publisher(LogDataGeneric, '/cf1/state_estimate', 10)
        self.supervisor_log = self.create_publisher(LogDataGeneric, '/cf1/supervisor', 10)
        self.mocap = self.create_publisher(NamedPoseArray, '/poses', 10)
        self.create_subscription(Twist, '/cf1/cmd_vel_legacy', self.command, 10)
        self.create_service(GetParameters, '/crazyflie_server/get_parameters', self.get_values)
        self.create_service(SetParameters, '/crazyflie_server/set_parameters', self.set_values)
        self.create_service(Arm, '/cf1/arm', self.arm)
        self.create_service(Land, '/cf1/land', self.land)
        self.create_service(Takeoff, '/cf1/takeoff', self.takeoff)
        self.create_service(GoTo, '/cf1/go_to', self.go_to)
        self.create_subscription(VelocityWorld, '/cf1/cmd_velocity_world',
                                 self.velocity_commands.append, 10)
        self.create_service(NotifySetpointsStop, '/cf1/notify_setpoints_stop', self.notify)
        self.create_service(Empty, '/cf1/emergency', self.emergency)
        self.state_timer = self.create_timer(0.01, self.publish_state)

    def get_values(self, request, response):
        if request.names == ['control_backend']:
            response.values = [ParameterValue(type=4, string_value=self.backend)]
            return response
        if any(name.split('.params.')[1] not in self.values for name in request.names):
            response.values = []  # Humble's response to an absent parameter.
            return response
        response.values = [ParameterValue(
            type=2 if isinstance(self.values[name.split('.params.')[1]], int) else 3,
            **({'integer_value': self.values[name.split('.params.')[1]]}
               if isinstance(self.values[name.split('.params.')[1]], int)
               else {'double_value': self.values[name.split('.params.')[1]]}))
            for name in request.names]
        return response

    def set_values(self, request, response):
        self.writes.append(request.parameters)
        for parameter in request.parameters:
            key = parameter.name.split('.params.')[1]
            if (self.reject_settings and key == 'flightmode.stabModeRoll'
                    and parameter.value.integer_value == 0):
                response.results.append(SetParametersResult(successful=False, reason='mock rejection'))
            else:
                self.values[key] = (parameter.value.integer_value if parameter.value.type == 2
                                    else parameter.value.double_value)
                response.results.append(SetParametersResult(successful=True))
        return response

    def arm(self, request, response):
        self.arms.append(request.arm)
        if not request.arm:
            self.disarmed_while_flying |= bool(self.supervisor_info() & SupervisorReader.FLYING)
        if not self.reject_arm and not self.locked:
            self.armed = request.arm or self.auto_arm
        return response

    def supervisor_info(self):
        if self.supervisor_override is not None:
            return self.supervisor_override
        now = time.monotonic()
        flying = (self.last_thrust_at is not None
                  and now - self.last_thrust_at < self.flying_hysteresis)
        if self.last_command_at is not None and self.armed:
            age = now - self.last_command_at
            # Warning holds the firmware in its flying state even after the
            # motor hysteresis expires, until commands resume or it locks.
            self.watchdog_warning = (flying or self.watchdog_warning) and age > 0.5
            if self.watchdog_warning and age > 2.0:
                self.locked, self.armed = True, False
        if self.locked:
            return SupervisorReader.LOCKED
        info = SupervisorReader.AUTO_ARM if self.auto_arm else 0
        if self.armed:
            info |= SupervisorReader.ARMED | SupervisorReader.CAN_FLY
            if flying or self.watchdog_warning:
                info |= SupervisorReader.FLYING
        else:
            info |= SupervisorReader.CAN_ARM
        return info

    def notify(self, request, response):
        self.events.append(('notify', request.remain_valid_millisecs))
        return response

    def land(self, request, response):
        self.events.append(('land', request.height))
        self.z = request.height
        return response

    def takeoff(self, request, response):
        self.trajectory_requests.append(('takeoff', request))
        self.z = request.height
        return response

    def go_to(self, request, response):
        self.trajectory_requests.append(('go_to', request))
        if request.relative:
            self.x += request.goal.x
            self.y += request.goal.y
            self.z += request.goal.z
            self.yaw += request.yaw
        else:
            self.x, self.y, self.z = request.goal.x, request.goal.y, request.goal.z
            self.yaw = request.yaw
        return response

    def emergency(self, request, response):
        self.events.append(('emergency', None))
        return response

    def command(self, message):
        self.commands.append(message)
        self.last_command_at = time.monotonic()
        if message.linear.z > 0:
            self.last_thrust_at = self.last_command_at
        if message.linear.z > 0 and self.started is None:
            self.started = time.monotonic()
        self.thrust_seen |= message.linear.z > 0

    def publish_state(self):
        info = self.supervisor_info()
        if self.publish_supervisor:
            self.supervisor_log.publish(LogDataGeneric(
                timestamp=int(time.monotonic() * 1000) % (1 << 24), values=[float(info)]))
        # Recovery tests must lose feedback after liftoff, otherwise the last
        # valid ground sample correctly permits immediate motor shutdown.
        self._state_failed |= self.fail_state and self.thrust_seen and self.z > 0.36
        if self._state_failed:
            return
        if self.started is not None and not self.events:
            elapsed = time.monotonic() - self.started
            # Scripted response tests mission sequencing, not aerodynamics.
            if elapsed < 0.3:
                self.z = 0.3 + 0.1 * elapsed / 0.3
            elif elapsed < 0.4:
                self.z = 0.4
            else:
                self.z = max(0.34, 0.4 - 0.06 * (elapsed - 0.4) / 0.3)
        message = LogDataGeneric(
            timestamp=int(time.monotonic() * 1000) % (1 << 24),
            values=[self.x * 1000, self.y * 1000, self.z * 1000,
                    0.0, 0.0, self.yaw, 0.0, 0.0, 0.0])
        message.header.frame_id = 'mocap'
        self.log.publish(message)
        named = NamedPose(name='cf1')
        named.pose.position.x, named.pose.position.y = self.x, self.y
        named.pose.position.z = self.z
        self.mocap.publish(NamedPoseArray(poses=[named]))


@pytest.fixture
def mission(monkeypatch, tmp_path):
    # Never use the user's active ROS domain (which may have real hardware).
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    # Unique absolute remaps also isolate commands if another process uses domain 97.
    namespace = '/crazyflie_control_test_' + uuid.uuid4().hex
    args = ['--ros-args']
    for name in (
        '/cf1/cmd_vel_legacy', '/cf1/state_estimate', '/poses',
        '/cf1/supervisor',
        '/cf1/takeoff', '/cf1/go_to', '/cf1/cmd_velocity_world',
        '/crazyflie_server/get_parameters', '/crazyflie_server/set_parameters',
        '/cf1/arm', '/cf1/land', '/cf1/notify_setpoints_stop', '/cf1/emergency',
    ):
        args.extend(['-r', f'{name}:={namespace}{name}'])
    rclpy.init(args=args, domain_id=97)
    server = MockServer()
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    node = Node('mission_test_client')
    node.reader = StateEstimateReader(node, 'cf1')
    try:
        yield node, server
    finally:
        node.destroy_node()
        executor.shutdown()
        thread.join(timeout=2)
        server.destroy_node()
        rclpy.shutdown()


def test_body_rate_reads_position_attitude_velocity_from_state_estimate(mission):
    node, server = mission
    server.state_timer.cancel()
    sample = LogDataGeneric(
        timestamp=(1 << 24) - 1,
        values=[1200.0, -2300.0, 3400.0, 4.0, -5.0, 179.0, 100.0, -200.0, 300.0])
    sample.header.frame_id = 'mocap'
    deadline = time.monotonic() + 2
    while node.reader.timestamp != sample.timestamp and time.monotonic() < deadline:
        server.log.publish(sample)
        rclpy.spin_once(node, timeout_sec=0.01)
    assert node.reader.topic == '/cf1/state_estimate'
    state = node.reader.snapshot()
    np.testing.assert_allclose(state.position, [1.2, -2.3, 3.4])
    np.testing.assert_allclose(state.attitude_deg, [4, -5, 179])
    np.testing.assert_allclose(state.velocity, [0.1, -0.2, 0.3])
    assert state.frame_id == 'mocap'


@pytest.mark.parametrize('mission_name', ['takeoff_hover_land', 'move_in_pattern', 'vel_cmd_demo'])
def test_imported_demos_use_per_drone_services_and_state_feedback(mission, mission_name):
    from crazyflie_control.takeoff_hover_land import TakeoffHoverLand
    from crazyflie_control.move_in_pattern import MoveInPattern
    from crazyflie_control.vel_cmd_demo import VelocityCommandDemo

    _, server = mission
    server.yaw = 45.0
    node_type = {'takeoff_hover_land': TakeoffHoverLand, 'move_in_pattern': MoveInPattern,
                 'vel_cmd_demo': VelocityCommandDemo}[mission_name]
    demo = node_type()
    demo.takeoff_height, demo.takeoff_duration, demo.land_duration = 0.1, 0.05, 0.05
    if mission_name == 'vel_cmd_demo':
        demo.waypoints = np.array([[0, 0, 0.4]])
        demo.heading_change = 0.0
    else:
        demo.hover_duration = 0.01
    if mission_name == 'move_in_pattern':
        demo.use_led_ring = False
        demo.edge_duration = 0.02
    try:
        demo.run()
        assert not demo.active
        assert demo.reader.topic == '/cf1/state_estimate'
        assert server.trajectory_requests[0][0] == 'takeoff'
        assert server.trajectory_requests[0][1].height == pytest.approx(0.4)
        assert server.events[-1][0] == 'land'
        assert server.events[-1][1] == pytest.approx(0.34)
        assert server.arms == [True, False]
        go_tos = [request for name, request in server.trajectory_requests if name == 'go_to']
        if mission_name == 'takeoff_hover_land':
            assert len(go_tos) == 1
            assert go_tos[0].yaw == pytest.approx(45.0)
        elif mission_name == 'move_in_pattern':
            assert len(go_tos) == 5
            np.testing.assert_allclose(
                np.sum([[request.goal.x, request.goal.y] for request in go_tos[:4]], axis=0), [0, 0])
            assert go_tos[-1].relative
            assert server.x == pytest.approx(demo.length / 2)
            assert server.y == pytest.approx(demo.width / 2)
        else:
            assert server.velocity_commands
            assert server.events[0][0] == 'notify'
    finally:
        demo.destroy_node()
