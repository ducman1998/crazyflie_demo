"""Reusable flight loop for PID takeoff/landing and replaceable tracking control.

To customize, create a subclass of BodyRateFlight:

- Custom trajectory: override trajectory(self, t) and return a Reference.
  t is elapsed tracking time in seconds. Use self.tracking_start_position and
  self.tracking_start_yaw_deg as the starting point, captured once after takeoff.
- Custom controller: override create_tracking_controller(self) and return your
  controller object. Load a DL model here; this runs before arming. The drone's
  self.thrust_base and self.thrust_min are already available.
  The controller must implement compute(position, orientation, linear_velocity,
  angular_velocity, reference, dt) and return a BodyRateCommand.
- move() already forwards state, reference, and dt to the selected controller.
  Override it only when you need additional logic for each control step.
- run() defines the mission: takeoff -> follow trajectory -> land.
  Override it for another sequence, keeping the mission inside with self._flight().

The base class handles timing, safety checks, and sending commands. Takeoff
and landing use their own PID. See CircleDemo in body_rate_circle_demo.py for
an example of both overrides using existing components, and PIDController in
body_rate_control.py for the controller interface.

Positions/linear velocities are world-frame metres and m/s. Orientation is
right-handed roll/pitch/yaw in degrees. Body rates are deg/s with body axes
x forward, y left, z up. Crazyflie sign conversions are handled internally.
The existing C++ server must already be running with state and mocap logging.
"""

from contextlib import contextmanager
import math
import signal
import sys
import time

import numpy as np
import rclpy
from crazyflie_interfaces.srv import Arm, Land, NotifySetpointsStop
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Empty

from .body_rate_control import BodyRateCommand, PIDController, Reference
from .body_rate_trajectories import line_reference
from .configuration import RATE_PARAMETERS, normalize_cf_id
from .state_estimate import MocapPoseGuard, StateEstimateReader, StateEstimateUnavailable
from .supervisor import SupervisorReader


def estimate_body_rates(previous, current):
    """Estimate standard body [p, q, r] in deg/s from firmware attitude samples."""
    dt = current.received_at - previous.received_at
    if dt <= 0 or dt > 0.2:
        raise ValueError('Angular velocity requires two recent, ordered samples')
    difference = (current.attitude_deg - previous.attitude_deg + 180) % 360 - 180
    roll_dot, pitch_dot, yaw_dot = difference / dt
    # Convert firmware pitch to standard pitch before the Euler-to-body transform.
    roll, pitch = np.deg2rad(current.attitude_deg[:2] * [1, -1])
    pitch_dot = -pitch_dot
    return np.array([
        roll_dot - yaw_dot * math.sin(pitch),
        pitch_dot * math.cos(roll) + yaw_dot * math.sin(roll) * math.cos(pitch),
        -pitch_dot * math.sin(roll) + yaw_dot * math.cos(roll) * math.cos(pitch),
    ])


class BodyRateFlight(Node):
    PREFLIGHT_TIMEOUT = 15.0
    PREFLIGHT_STABLE_DURATION = 1.0
    ARM_TIMEOUT = 3.0
    MOTOR_STOP_TIMEOUT = 5.0
    HORIZONTAL_SAFETY_MARGIN = 0.75
    # Firmware retains its flying condition for 2 s after the motors stop.
    MOTOR_STOP_MIN_DURATION = 2.2

    def __init__(self, crazyflie_id='cf1', takeoff_height=1.0, tracking_duration=3.0,
                 takeoff_duration=4.0, land_duration=4.0, control_rate_hz=50.0,
                 node_name='body_rate_flight'):
        super().__init__(node_name)
        for name, default in (
            ('crazyflie_id', str(crazyflie_id)), ('takeoff_height', float(takeoff_height)),
            ('tracking_duration', float(tracking_duration)),
            ('takeoff_duration', float(takeoff_duration)), ('land_duration', float(land_duration)),
            ('control_rate_hz', float(control_rate_hz)),
        ):
            setattr(self, name, self.declare_parameter(name, default).value)
        self._validate_options()
        self.period = 1.0 / self.control_rate_hz
        self.name = normalize_cf_id(self.crazyflie_id)
        self.reader = StateEstimateReader(self, self.name)
        self.mocap = MocapPoseGuard(self, self.name)
        self.supervisor = SupervisorReader(self, self.name)
        self.publisher = self.create_publisher(Twist, f'/{self.name}/cmd_vel_legacy', 1)
        self.get_client = self.create_client(GetParameters, '/crazyflie_server/get_parameters')
        self.set_client = self.create_client(SetParameters, '/crazyflie_server/set_parameters')
        self.arm_client = self.create_client(Arm, f'/{self.name}/arm')
        self.land_client = self.create_client(Land, f'/{self.name}/land')
        self.notify_client = self.create_client(
            NotifySetpointsStop, f'/{self.name}/notify_setpoints_stop')
        self.emergency_client = self.create_client(Empty, f'/{self.name}/emergency')
        self.interrupted = self.airborne = False
        self._thrust_sent = False
        self.ground_z = None
        self.horizontal_safety_radius = self.HORIZONTAL_SAFETY_MARGIN
        self.dt = self.period
        self.angular_velocity = np.zeros(3)

    def _validate_options(self):
        if not math.isfinite(self.control_rate_hz) or not 50 <= self.control_rate_hz <= 100:
            raise ValueError('control_rate_hz must be between 50 and 100 Hz')
        for name in ('takeoff_height', 'tracking_duration', 'takeoff_duration', 'land_duration'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        if self.takeoff_height <= 0.05:
            raise ValueError('takeoff_height must exceed the 0.05 m touchdown threshold')

    def takeoff(self):
        """Ramp the altitude reference upward using the fixed PID controller."""
        state = self._checked_state(initial=True)
        start = state.position.copy()
        end = start.copy()
        end[2] = self.ground_z + self.takeoff_height
        self.pid_controller.reset()
        self._execute(
            lambda t: line_reference(t, start, end, self.takeoff_duration, state.attitude_deg[2]),
            self.takeoff_duration, self._pid_command)
        self._checked_state(require_takeoff_height=True)
        if (type(self.tracking_controller) is PIDController
                and self.tracking_controller.parameters == self.pid_controller.parameters):
            # A cold PID loses the thrust trim accumulated during takeoff.
            self.tracking_controller.copy_state_from(self.pid_controller)

    def trajectory(self, t):
        """Hold measured XY/yaw at the requested takeoff altitude; override as needed."""
        position = self.tracking_start_position.copy()
        position[2] = self.ground_z + self.takeoff_height
        return Reference(position, yaw_deg=self.tracking_start_yaw_deg)

    def create_tracking_controller(self):
        """Override to construct another controller before arming; see PIDController.compute()."""
        return PIDController(self.thrust_base, self.thrust_min)

    def move(self, current_position, current_orientation, current_linear_velocity,
             current_angular_velocity, reference):
        """Return body rates and thrust from the selected tracking controller.

        Body axes: x forward, y left, z up. State inputs are 3-element arrays.

        - current_position: [x, y, z], world frame, metres.
        - current_orientation: [roll, pitch, yaw], degrees.
        - current_linear_velocity: [vx, vy, vz], world frame, m/s.
        - current_angular_velocity: estimated [p, q, r], body frame, deg/s.
        - reference: desired position, velocity, acceleration, and yaw; see Reference.
        - Output: BodyRateCommand(roll_rate_deg_s, pitch_rate_deg_s,
          yaw_rate_deg_s, thrust_pwm).
        """
        return self.tracking_controller.compute(
            current_position, current_orientation, current_linear_velocity,
            current_angular_velocity, reference, dt=self.dt)

    def follow_trajectory(self, trajectory, duration):
        """Track trajectory(t), anchoring its start to one measured airborne state."""
        state = self._checked_state()
        self.tracking_start_position = state.position.copy()
        self.tracking_start_yaw_deg = float(state.attitude_deg[2])
        self._execute(trajectory, duration, self.move)

    def land(self):
        """PID descent; stop commands immediately when touchdown is detected."""
        state = self._checked_state()
        start = state.position.copy()
        end = start.copy()
        end[2] = self.ground_z + 0.04
        if (type(self.tracking_controller) is PIDController
                and self.tracking_controller.parameters == self.pid_controller.parameters):
            self.pid_controller.copy_state_from(self.tracking_controller)
        else:
            self.pid_controller.reset()
        self._execute(
            lambda t: line_reference(t, start, end, self.land_duration, state.attitude_deg[2]),
            self.land_duration, self._pid_command, landing=True)

    def run(self):
        with self._flight():
            self.takeoff()
            self.follow_trajectory(self.trajectory, self.tracking_duration)
            self.land()

    def _pid_command(self, position, orientation, linear_velocity, angular_velocity,
                     reference):
        return self.pid_controller.compute(
            position, orientation, linear_velocity, angular_velocity, reference, dt=self.dt)

    def _execute(self, trajectory, duration, controller, landing=False):
        self._validate_duration(duration)
        started = previous = next_tick = time.monotonic()
        deadline = started + duration + (2.0 if landing else 0.0)
        while time.monotonic() < deadline:
            self._wait(max(0.0, next_tick - time.monotonic()))
            for _ in range(4):
                rclpy.spin_once(self, timeout_sec=0.0)
            now = time.monotonic()
            state = self._checked_state(control_gap=now - previous)
            if landing and self._touchdown(state):
                self._zero_thrust()
                self.airborne = False
                return
            self.dt = max(now - previous, self.period if previous == started else 1e-6)
            reference = self._checked_reference(trajectory(min(now - started, duration)))
            if state.received_at != self.previous_state.received_at:
                self.angular_velocity = estimate_body_rates(self.previous_state, state)
                self.previous_state = state
            orientation = state.attitude_deg * [1, -1, 1]
            command = controller(state.position.copy(), orientation,
                                 state.velocity.copy(), self.angular_velocity.copy(),
                                 reference)
            # Reject stale output if a replacement controller blocks the loop.
            self._checked_state(control_gap=time.monotonic() - now)
            self._apply_command(command)
            previous, next_tick = now, max(next_tick + self.period, now)
        if landing:
            raise RuntimeError('Landing timed out before confirmed touchdown')

    @staticmethod
    def _validate_duration(duration):
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError('Trajectory duration must be finite and positive')

    def _checked_reference(self, reference):
        if not isinstance(reference, Reference):
            raise TypeError('trajectory(t) must return a Reference')
        if np.linalg.norm(reference.position[:2] - self.anchor) > self.horizontal_safety_radius:
            raise RuntimeError('Trajectory reference left the horizontal safety radius')
        if not self.ground_z - 0.05 <= reference.position[2] <= self.ground_z + self.takeoff_height + 0.5:
            raise RuntimeError('Trajectory reference left the altitude envelope')
        return reference

    def _check_running(self):
        if self.interrupted or not rclpy.ok():
            raise InterruptedError('Flight interrupted')

    def _checked_state(self, initial=False, control_gap=0.0, require_takeoff_height=False):
        self._check_running()
        state = self.reader.snapshot()
        position = self.mocap.snapshot()
        if control_gap > 0.15:
            raise RuntimeError('Control loop stalled')
        if np.max(np.abs(state.attitude_deg[:2])) > 30:
            raise RuntimeError('Tilt exceeds 30 degrees')
        if np.linalg.norm(state.velocity) > (0.5 if initial else 2.0):
            raise RuntimeError('Estimated speed exceeds the safety limit')
        if np.linalg.norm(state.position - position) > 0.5:
            raise RuntimeError('Onboard position disagrees with mocap')
        if self.ground_z is not None and not initial:
            if np.linalg.norm(state.position[:2] - self.anchor) > self.horizontal_safety_radius:
                raise RuntimeError('Horizontal position left the safety radius')
            if not self.ground_z - 0.05 <= state.position[2] <= self.ground_z + self.takeoff_height + 0.5:
                raise RuntimeError('Altitude left the flight envelope')
        if require_takeoff_height:
            minimum = self.ground_z + self.takeoff_height - min(0.2, self.takeoff_height / 2)
            if state.position[2] < minimum:
                raise RuntimeError('Takeoff did not reach the requested height')
        return state

    def _preflight(self):
        backend = self._call(self.get_client, GetParameters.Request(names=['control_backend'])).values
        if len(backend) != 1 or backend[0].type != 4 or backend[0].string_value != 'cpp':
            raise RuntimeError('Start server.launch.py with the C++ backend')
        thrust = self._read_firmware(['posCtlPid.thrustBase', 'posCtlPid.thrustMin'])
        self.thrust_base, self.thrust_min = thrust['posCtlPid.thrustBase'], thrust['posCtlPid.thrustMin']
        self.pid_controller = PIDController(self.thrust_base, self.thrust_min)
        self.tracking_controller = self.create_tracking_controller()
        if not callable(getattr(self.tracking_controller, 'compute', None)):
            raise TypeError('Tracking controller must provide compute()')
        deadline, stable_since = time.monotonic() + self.PREFLIGHT_TIMEOUT, None
        issue = 'Waiting for state and mocap'
        while time.monotonic() < deadline:
            self._check_running()
            self._wait(self.period)
            try:
                state = self._checked_state(initial=True)
                info = self.supervisor.snapshot()
            except RuntimeError as error:
                issue, stable_since = str(error), None
                continue
            self.supervisor.check_faults(info)
            if info & SupervisorReader.FLYING or not info & (
                    SupervisorReader.CAN_ARM | SupervisorReader.CAN_FLY):
                issue, stable_since = 'Firmware is not ready for a new flight', None
                continue
            if stable_since is None:
                stable_since = time.monotonic()
            if time.monotonic() - stable_since >= self.PREFLIGHT_STABLE_DURATION:
                self.get_logger().info(
                    f'{self.name}: preflight passed; thrust_base={self.thrust_base:.0f}')
                return state
        raise RuntimeError(f'Preflight timed out: {issue}')

    @contextmanager
    def _flight(self):
        self._preflight()
        original = self._read_firmware(list(RATE_PARAMETERS))
        try:
            self._write_firmware(RATE_PARAMETERS)
            self._check_running()
            arming_started = time.monotonic()
            self._call(self.arm_client, Arm.Request(arm=True))
            self._zero_thrust()
            self._confirm_armed(arming_started)
            initial = self._checked_state(initial=True)
            self.ground_z = float(initial.position[2])
            self.anchor = initial.position[:2].copy()
            self.previous_state = initial
            yield
        except BaseException:
            if self.airborne and rclpy.ok():
                self._recover()
            raise
        finally:
            if not self.airborne and rclpy.ok():
                errors = []
                for action in (
                    self._stop_motors,
                    lambda: self._call(self.arm_client, Arm.Request(arm=False), 2.0),
                    lambda: self._write_firmware(original),
                ):
                    try:
                        action()
                    except Exception as error:
                        errors.append(str(error))
                        self.get_logger().error(f'Cleanup failed: {error}')
                if errors and sys.exc_info()[0] is None:
                    raise RuntimeError('; '.join(errors))

    def _apply_command(self, command):
        rates = (command.roll_rate_deg_s, command.pitch_rate_deg_s, command.yaw_rate_deg_s)
        if (not all(math.isfinite(v) and abs(v) <= 180 for v in rates)
                or not math.isfinite(command.thrust_pwm) or not 0 <= command.thrust_pwm <= 60000):
            raise ValueError('Invalid or out-of-bounds body-rate/thrust command')
        message = Twist()
        # Convert standard body rates to the C++ server's legacy wire fields.
        message.linear.x = float(command.pitch_rate_deg_s)
        message.linear.y = float(command.roll_rate_deg_s)
        message.linear.z = float(command.thrust_pwm)
        message.angular.z = -float(command.yaw_rate_deg_s)
        self.airborne |= command.thrust_pwm > 0
        self._thrust_sent |= command.thrust_pwm > 0
        self.publisher.publish(message)

    def _zero_thrust(self):
        for _ in range(math.ceil(0.2 * self.control_rate_hz)):
            self._apply_command(BodyRateCommand())
            self._wait(self.period)

    def _confirm_armed(self, started):
        deadline = time.monotonic() + self.ARM_TIMEOUT
        while rclpy.ok() and time.monotonic() < deadline:
            self._check_running()
            self._apply_command(BodyRateCommand())
            self._wait(self.period)
            try:
                info = self.supervisor.snapshot(newer_than=started)
            except StateEstimateUnavailable:
                continue
            self.supervisor.check_faults(info)
            required = SupervisorReader.ARMED | SupervisorReader.CAN_FLY
            if info & required == required:
                return
        raise RuntimeError('Firmware did not confirm arming; no nonzero thrust was sent')

    def _stop_motors(self):
        """Keep the watchdog fed until firmware has forgotten the previous flight."""
        started = time.monotonic()
        minimum = self.MOTOR_STOP_MIN_DURATION if self._thrust_sent else 0.2
        settled_after = started + minimum
        deadline = started + self.MOTOR_STOP_TIMEOUT
        self.get_logger().info('Sending zero thrust until firmware confirms motors stopped')
        while rclpy.ok() and time.monotonic() < deadline:
            # Cleanup must keep running after Ctrl-C, without _check_running().
            self._apply_command(BodyRateCommand())
            self._wait(self.period)
            try:
                info = self.supervisor.snapshot(newer_than=settled_after)
            except StateEstimateUnavailable:
                continue
            self.supervisor.check_faults(info)
            if not info & SupervisorReader.FLYING:
                self.get_logger().info('Firmware confirms motors stopped; completing cleanup')
                return
        raise RuntimeError('Firmware did not confirm motors stopped during zero-thrust cleanup')

    def _touchdown(self, state=None):
        try:
            state = self.reader.snapshot() if state is None else state
        except RuntimeError:
            return False
        return (self.ground_z - 0.1 <= state.position[2] <= self.ground_z + 0.05
                and state.velocity[2] <= 0.2)

    def _recover(self):
        self.get_logger().error('Flight interrupted; requesting onboard landing')
        try:
            if not self._touchdown():
                self._call(self.notify_client, NotifySetpointsStop.Request(remain_valid_millisecs=100), 2.0)
                self._wait(0.2)
                self._call(self.land_client, Land.Request(
                    height=self.ground_z + 0.04,
                    duration=Duration(seconds=self.land_duration).to_msg()), 2.0)
                deadline = time.monotonic() + self.land_duration + 0.5
                while rclpy.ok() and time.monotonic() < deadline and not self._touchdown():
                    self._wait(self.period)
            self.airborne = not self._touchdown()
            if self.airborne:
                self.get_logger().error('Touchdown unconfirmed; leaving onboard landing active')
        except Exception as error:
            self.get_logger().error(f'Fallback landing failed: {error}; requesting emergency stop')
            try:
                self._call(self.emergency_client, Empty.Request(), 2.0)
                self.airborne = False
            except Exception as stop_error:
                self.get_logger().error(f'Emergency stop failed: {stop_error}')

    def _wait(self, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=max(0.0, min(deadline - time.monotonic(), self.period)))

    def _call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'Service unavailable: {client.srv_name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f'Service timed out: {client.srv_name}')
        result = future.result()
        if result is None:
            raise RuntimeError(f'Service failed: {client.srv_name}')
        return result

    def _read_firmware(self, names):
        values = self._call(self.get_client, GetParameters.Request(
            names=[f'{self.name}.params.{name}' for name in names])).values
        if len(values) != len(names) or any(value.type not in (2, 3) for value in values):
            raise RuntimeError('Firmware parameters unavailable: ' + ', '.join(names))
        result = {name: value.integer_value if value.type == 2 else value.double_value
                  for name, value in zip(names, values)}
        if not all(math.isfinite(value) for value in result.values()):
            raise ValueError('Non-finite firmware parameter')
        return result

    def _write_firmware(self, values):
        results = self._call(self.set_client, SetParameters.Request(parameters=[
            Parameter(f'{self.name}.params.{key}', value=value).to_parameter_msg()
            for key, value in values.items()])).results
        if len(results) != len(values) or any(not result.successful for result in results):
            raise RuntimeError('Firmware parameter update rejected')


def run_flight(node_type, args=None):
    # Keep ROS alive during Ctrl-C so the onboard landing service remains usable.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node, handlers = None, {}
    try:
        node = node_type()

        def request_stop(signum, frame):
            node.interrupted = True

        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, request_stop)
        node.run()
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
