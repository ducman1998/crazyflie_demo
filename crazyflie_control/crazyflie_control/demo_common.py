"""Per-drone services and fresh state feedback shared by the flight demos."""

import math
import signal
import time

import rclpy
from crazyflie_interfaces.msg import VelocityWorld
from crazyflie_interfaces.srv import Arm, GoTo, Land, NotifySetpointsStop, Takeoff
from rcl_interfaces.srv import SetParameters
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions

from .configuration import normalize_cf_id
from .state_estimate import StateEstimateReader, StateEstimateUnavailable


def wrap_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class FlightDemo(Node):
    """Control one selected CF without swarm broadcasts or /pose logging."""

    def __init__(self, name):
        super().__init__(name)
        self.cf_name = normalize_cf_id(self.declare_parameter('crazyflie_id', 'cf1').value)
        self.prefix = '/' + self.cf_name
        self.state_timeout = self.positive_parameter('state_timeout', 1.0)
        self.service_timeout = self.positive_parameter('service_timeout', 10.0)
        self.startup_timeout = self.positive_parameter('state_startup_timeout', 10.0)
        self.takeoff_height = self.positive_parameter('takeoff_height', 1.0)
        self.takeoff_duration = self.positive_parameter('takeoff_duration', 3.0)
        self.land_duration = self.positive_parameter('land_duration', 3.0)
        self.land_height = self.positive_parameter('land_height', 0.04)
        self.arm_on_start = self.declare_parameter('arm_on_start', True).value
        self.reader = StateEstimateReader(self, self.cf_name, max_message_age=self.state_timeout)
        self.velocity_publisher = self.create_publisher(
            VelocityWorld, self.prefix + '/cmd_velocity_world', 1)
        self.takeoff_client = self.create_client(Takeoff, self.prefix + '/takeoff')
        self.land_client = self.create_client(Land, self.prefix + '/land')
        self.go_to_client = self.create_client(GoTo, self.prefix + '/go_to')
        self.arm_client = self.create_client(Arm, self.prefix + '/arm')
        self.notify_client = self.create_client(
            NotifySetpointsStop, self.prefix + '/notify_setpoints_stop')
        self.parameters_client = self.create_client(
            SetParameters, '/crazyflie_server/set_parameters')
        self.stop_requested = False
        self.ground_z = None
        self.active = False
        self.streaming = False

    def positive_parameter(self, name, default):
        value = float(self.declare_parameter(name, default).value)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be finite and positive')
        return value

    def check_running(self):
        if self.stop_requested or not rclpy.ok():
            raise InterruptedError('Flight interrupted')

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=self.service_timeout):
            raise RuntimeError(f'Service unavailable: {client.srv_name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.service_timeout)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f'Service timed out: {client.srv_name}')
        result = future.result()
        if result is None:
            raise RuntimeError(f'Service failed: {client.srv_name}')
        return result

    def state(self):
        # Drain a bounded number of callbacks; this also works at 50/100 Hz.
        for _ in range(4):
            rclpy.spin_once(self, timeout_sec=0.0)
        return self.reader.snapshot(self.state_timeout)

    def sleep(self, seconds, require_state=True, ignore_stop=False):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            if not ignore_stop:
                self.check_running()
            rclpy.spin_once(self, timeout_sec=max(0.0, min(deadline - time.monotonic(), 0.02)))
            if require_state:
                self.reader.snapshot(self.state_timeout)

    def prepare(self):
        deadline = time.monotonic() + self.startup_timeout
        while time.monotonic() < deadline:
            self.check_running()
            rclpy.spin_once(self, timeout_sec=0.02)
            try:
                state = self.reader.snapshot(self.state_timeout)
            except StateEstimateUnavailable:
                continue
            self.ground_z = float(state.position[2])
            self.get_logger().info(
                f'{self.cf_name}: state input {self.reader.topic}, '
                f'start position={state.position.round(3)} m')
            return state
        raise RuntimeError(f'No fresh state on {self.reader.topic}; takeoff cancelled')

    def takeoff(self):
        if self.ground_z is None:
            self.prepare()
        self.check_running()
        self.active = True  # A timed-out request could still execute on the server.
        if self.arm_on_start:
            self.call(self.arm_client, Arm.Request(arm=True))
        target = self.ground_z + self.takeoff_height
        self.call(self.takeoff_client, Takeoff.Request(
            height=target, duration=Duration(seconds=self.takeoff_duration).to_msg()))
        self.sleep(self.takeoff_duration + 0.5)

    def go_to(self, goal, yaw, duration, relative=False):
        self.check_running()
        request = GoTo.Request(
            yaw=float(math.degrees(yaw)), relative=relative,
            duration=Duration(seconds=duration).to_msg())
        request.goal.x, request.goal.y, request.goal.z = (float(v) for v in goal)
        self.call(self.go_to_client, request)
        self.sleep(duration)

    def velocity(self, velocity, yaw_rate_deg_s=0.0):
        self.check_running()
        message = VelocityWorld()
        message.header.stamp = self.get_clock().now().to_msg()
        message.vel.x, message.vel.y, message.vel.z = (float(v) for v in velocity)
        message.yaw_rate = float(yaw_rate_deg_s)
        self.velocity_publisher.publish(message)
        self.streaming = True

    def set_firmware(self, values):
        request = SetParameters.Request(parameters=[
            Parameter(f'{self.cf_name}.params.{key}', value=value).to_parameter_msg()
            for key, value in values.items()])
        results = self.call(self.parameters_client, request).results
        if len(results) != len(values) or any(not result.successful for result in results):
            raise RuntimeError('Firmware parameter update rejected: ' + ', '.join(values))

    def land(self, ignore_stop=False):
        if self.streaming:
            # Publish one final neutral command, then yield streaming priority.
            message = VelocityWorld()
            message.header.stamp = self.get_clock().now().to_msg()
            self.velocity_publisher.publish(message)
            self.call(self.notify_client, NotifySetpointsStop.Request(remain_valid_millisecs=100))
            self.sleep(0.2, require_state=False, ignore_stop=ignore_stop)
            self.streaming = False
        self.call(self.land_client, Land.Request(
            height=float(self.ground_z + self.land_height),
            duration=Duration(seconds=self.land_duration).to_msg()))
        self.sleep(self.land_duration + 0.5, require_state=False, ignore_stop=ignore_stop)
        self.active = False
        try:
            state = self.state()
            touchdown = (state.position[2] <= self.ground_z + self.land_height + 0.1
                         and abs(state.velocity[2]) <= 0.2)
        except StateEstimateUnavailable:
            touchdown = False
        if self.arm_on_start and touchdown:
            self.call(self.arm_client, Arm.Request(arm=False))
        elif not touchdown:
            self.get_logger().warning('Landing requested; fresh telemetry did not confirm touchdown')


def run_demo(node_type, args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    handlers = {}
    try:
        node = node_type()

        def request_stop(signum, frame):
            node.stop_requested = True

        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, request_stop)
        node.run()
    except BaseException:
        if node is not None and node.active and rclpy.ok():
            node.get_logger().error('Mission interrupted; requesting landing')
            try:
                node.land(ignore_stop=True)
            except Exception as error:
                node.get_logger().error(f'Landing request failed: {error}')
        raise
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
