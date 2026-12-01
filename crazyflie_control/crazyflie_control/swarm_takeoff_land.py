"""Fly enabled drones to assigned altitude layers, then land together."""

from dataclasses import dataclass
import math
import os
from pathlib import Path
import select
import signal
import termios
import time
import tty

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from crazyflie_interfaces.msg import VelocityWorld
from crazyflie_interfaces.srv import Arm, Land, NotifySetpointsStop
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
import yaml

from .state_estimate import (
    MocapPoseCache, MocapPoseGuard, StateEstimateReader, StateEstimateUnavailable,
)
from .supervisor import SupervisorReader
from .swarm_experiment import SwarmExperiment
from .swarm_support import (
    StationaryWindow, SwarmDrone, altitude_layers, swarm_inventory,
)


class GroundReadinessPending(RuntimeError):
    """A grounded drone needs more readiness feedback before accepting Enter."""


@dataclass
class DroneHandle:
    spec: SwarmDrone
    reader: StateEstimateReader
    mocap: MocapPoseGuard | None
    supervisor: SupervisorReader
    clients: dict
    stop_publisher: object
    velocity_publisher: object
    window: StationaryWindow
    ground_z: float = 0.0
    flight_height: float = 0.5
    hold_xy: tuple = (0.0, 0.0)
    yaw_deg: float = 0.0
    phase: str = 'ground'
    arm_requested: bool = False
    takeoff_requested: bool = False
    touchdown_confirmed: bool = False
    landing_cutoff: bool = False
    vertical_integral: float = 0.0
    last_vertical_command: float = 0.0


class SwarmTakeoffLand(Node):
    # This firmware holds its flying flag for 2 s after low thrust. Keep feeding
    # zero commands until the flag clears, before asking it to disarm.
    MOTOR_STOP_MIN_DURATION = 2.2
    MOTOR_STOP_TIMEOUT = 5.0
    SETTLE_DURATION = 0.2
    CONTROL_GAP_TIMEOUT = 0.15
    SETPOINT_HANDOFF_DELAY = 0.10

    def __init__(self, *, use_mocap=True):
        super().__init__('swarm_takeoff_land')
        self.use_mocap = use_mocap
        default_inventory = (Path(get_package_share_directory('crazyflie_control')) /
                             'config/crazyflie_single_marker.yaml')
        path = self.declare_parameter('crazyflies_yaml_file', str(default_inventory)).value
        with open(path, encoding='utf-8') as file:
            self.inventory_config = yaml.safe_load(file)
            inventory = swarm_inventory(self.inventory_config)
        self.frame_id = self.declare_parameter('frame_id', 'mocap').value
        experiment_directory = self.declare_parameter(
            'experiment_directory', str(Path.cwd() / 'experiments')).value
        self.experiment = SwarmExperiment(
            experiment_directory, self.frame_id, [drone.name for drone in inventory])
        for name, default in (
            ('takeoff_height', 0.5), ('takeoff_duration', 3.0), ('hover_duration', 2.0),
            ('altitude_layer_spacing', 0.15),
            ('land_duration', 2.0), ('land_height', 0.03),
            ('landing_approach_height', 0.20), ('landing_speed', 0.08),
            ('landing_max_acceleration', 0.4), ('landing_velocity_ki', 1.0),
            ('landing_touchdown_tolerance', 0.008),
            ('landing_stop_height', 0.05),
            ('descent_duration', 3.0),
            ('control_rate_hz', 50.0), ('position_tolerance', 0.05),
            ('max_altitude_spread', 0.04),
            ('velocity_kp_xy', 1.5), ('velocity_kp_z', 2.0), ('velocity_damping', 0.2),
            ('velocity_ki_z', 0.10), ('max_vertical_integral', 0.10),
            ('max_horizontal_speed', 0.20), ('max_vertical_speed', 0.60),
            ('yaw_kp', 1.5), ('max_yaw_rate', 30.0),
            ('preflight_window', 3.0), ('preflight_timeout', 45.0),
            ('initial_position_tolerance', 0.15), ('max_position_spread', 0.04),
            ('max_position_drift', 0.02), ('stationary_speed', 0.10),
            ('state_timeout', 0.3), ('mocap_timeout', 0.6), ('mocap_tolerance', 0.15),
            ('service_timeout', 5.0), ('phase_timeout', 5.0),
            ('height_tolerance', 0.03), ('horizontal_tolerance', 0.25),
        ):
            value = float(self.declare_parameter(name, default).value)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
            setattr(self, name, value)
        min_samples = self.declare_parameter('preflight_min_samples', 20).value
        self.altitude_layers = self.declare_parameter('altitude_layers', 3).value
        layers = altitude_layers(inventory, self.altitude_layers)
        if not isinstance(min_samples, int) or min_samples < 2:
            raise ValueError('preflight_min_samples must be an integer >= 2')
        if self.preflight_timeout <= self.preflight_window:
            raise ValueError('preflight_timeout must exceed preflight_window')
        if not self.height_tolerance < self.landing_approach_height < self.takeoff_height:
            raise ValueError('Require height_tolerance < landing_approach_height < takeoff_height')
        if self.landing_speed > self.max_vertical_speed:
            raise ValueError('landing_speed must not exceed max_vertical_speed')
        if self.landing_touchdown_tolerance >= self.landing_approach_height:
            raise ValueError('landing_touchdown_tolerance must be below landing_approach_height')
        if not (self.landing_touchdown_tolerance < self.landing_stop_height
                < self.landing_approach_height):
            raise ValueError(
                'Require landing_touchdown_tolerance < landing_stop_height < landing_approach_height')
        self.mocap_cache = MocapPoseCache(
            self, [spec.name for spec in inventory], max_message_age=self.mocap_timeout
        ) if self.use_mocap else None
        self.drones = []
        for spec in inventory:
            clients = {name: self.create_client(kind, f'/{spec.name}/{name}')
                       for name, kind in (('arm', Arm), ('land', Land),
                                          ('notify_setpoints_stop', NotifySetpointsStop))}
            self.drones.append(DroneHandle(
                spec, StateEstimateReader(self, spec.name, max_message_age=self.state_timeout),
                self.mocap_cache.guards[spec.name] if self.mocap_cache is not None else None,
                SupervisorReader(self, spec.name), clients,
                self.create_publisher(Twist, f'/{spec.name}/cmd_vel_legacy', 1),
                self.create_publisher(VelocityWorld, f'/{spec.name}/cmd_velocity_world', 1),
                StationaryWindow(self.preflight_window, self.state_timeout, min_samples),
                flight_height=self.takeoff_height + layers[spec.name] * self.altitude_layer_spacing))
        self.stop_requested, self.monitor_enabled = False, False
        self.next_monitor_at = 0.0
        self.height_trajectory = self.last_velocity_command = None
        self.trajectory_started = 0.0
        self.trajectory_elapsed, self.reference_z, self.progress_scale = 0.0, 0.0, 1.0
        self.next_flight_report_at = 0.0
        self.position_issues = []
        self.recording_publisher = self.create_publisher(
            Bool, '/swarm/recording',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.recording_publisher.publish(Bool(data=False))
        self.create_timer(1.0 / self.control_rate_hz, self.publish_velocity_setpoints)
        self.create_timer(1.0 / self.control_rate_hz, self.record_state_samples)
        self.get_logger().info(f'Velocity command rate: {self.control_rate_hz:g} Hz')
        self.get_logger().info(
            'World-velocity flight with assigned absolute Z targets: ' +
            ', '.join(f'{d.spec.name}={d.flight_height:.2f} m' for d in self.drones) + '; '
            f'landing velocity cutoff at {self.landing_stop_height:.3f} m clearance; '
            'enabled drones: ' +
            ', '.join(d.spec.name for d in self.drones))
        if not self.use_mocap:
            self.get_logger().info(
                'Position feedback and checks use onboard state estimates; no /poses subscription')

    def record_state_samples(self):
        if self.experiment.started_at is None or self.experiment.ended_at is not None:
            return
        now, ros_time = time.monotonic(), self.get_clock().now().nanoseconds
        for drone in self.drones:
            state = drone.reader.state
            if (state is None or now - state.received_at > self.state_timeout
                    or (state.frame_id and state.frame_id != self.frame_id)):
                continue
            mocap = (drone.mocap.position if drone.mocap is not None
                     and drone.mocap.received_at is not None
                     and now - drone.mocap.received_at <= self.mocap_timeout else None)
            try:
                supervisor = drone.supervisor.snapshot()
            except StateEstimateUnavailable:
                supervisor = None
            reference = (self.target_height(drone, self.reference_z)
                         if self.height_trajectory is not None else None)
            command = (drone.last_vertical_command if self.height_trajectory is not None
                       and not drone.landing_cutoff else None)
            self.experiment.record(
                drone.spec.name, state, ros_time, drone.phase, mocap=mocap,
                reference_z=reference, command_vz=command, supervisor=supervisor,
                landing_cutoff=drone.landing_cutoff)

    def save_experiment(self):
        directory = self.experiment.save()
        if directory is not None:
            self.get_logger().info(f'Experiment saved to {directory}')
            if self.experiment.plot_error:
                self.get_logger().warning(
                    f'CSV and settings saved; overview plot failed: {self.experiment.plot_error}')
        return directory

    def target_height(self, drone, reference_z):
        if self.height_trajectory is None:
            return reference_z + drone.flight_height - self.takeoff_height
        # Share profile timing, while each drone travels between its own ground
        # and assigned layer. The completed ascent keeps its layer during hover
        # and rotation; descent converges to individual measured ground heights.
        start_z, end_z, _ = self.height_trajectory
        fraction = float(np.clip((reference_z - start_z) / (end_z - start_z), 0.0, 1.0))
        if end_z < start_z:
            return drone.flight_height + fraction * (drone.ground_z - drone.flight_height)
        return drone.ground_z + fraction * (drone.flight_height - drone.ground_z)

    def horizontal_reference(self, drone, now):
        """World XY position and feedforward velocity; stationary by default."""
        return np.asarray(drone.hold_xy), np.zeros(2)

    def horizontal_monitor_center(self, drone):
        return np.asarray(drone.spec.initial_position[:2])

    def publish_velocity_setpoints(self):
        # Keep motor-stop commands alive during touchdown waits and recovery,
        # independently of the remaining drones' velocity trajectory.
        for drone in self.drones:
            if drone.landing_cutoff and drone.phase != 'landed':
                drone.stop_publisher.publish(Twist())
        if self.height_trajectory is None or self.stop_requested:
            return
        now = time.monotonic()
        # Allow three configured command periods at low rates, while retaining
        # the existing 150 ms floor at higher rates. Firmware watchdogs remain
        # independent of this host scheduling check.
        gap_timeout = max(self.CONTROL_GAP_TIMEOUT, 3.0 / self.control_rate_hz)
        if (self.last_velocity_command is not None
                and now - self.last_velocity_command > gap_timeout):
            raise RuntimeError(
                f'Velocity command stream stalled for {now - self.last_velocity_command:.3f} s')
        self.monitor()
        self.next_monitor_at = time.monotonic() + 0.02
        samples = [(drone, *self.sensors(drone)[:2]) for drone in self.drones]
        for drone, _, _ in samples:
            if not drone.landing_cutoff and drone.velocity_publisher.get_subscription_count() == 0:
                raise RuntimeError(f'{drone.spec.name}: no subscriber for cmd_velocity_world')
        dt = (1.0 / self.control_rate_hz if self.last_velocity_command is None
              else max(now - self.last_velocity_command, 1e-6))
        start_z, end_z, duration = self.height_trajectory
        errors = np.array([
            [state.position[2] - self.target_height(drone, self.reference_z),
             mocap[2] - self.target_height(drone, self.reference_z)]
            for drone, state, mocap in samples])
        error = float(np.max(np.abs(errors)))
        spread = float(np.max(np.ptp(errors, axis=0)))
        # Advance both profiles on time. Feedback corrects each drone's motion
        # without pausing and restarting the common reference during descent.
        self.progress_scale = 1.0
        self.trajectory_elapsed = min(duration, now - self.trajectory_started)
        fraction = self.trajectory_elapsed / duration
        # Shared minimum-jerk profile: zero reference velocity/acceleration at each end.
        blend = fraction ** 3 * (10.0 - 15.0 * fraction + 6.0 * fraction ** 2)
        z = float(start_z + blend * (end_z - start_z))
        previous_z = self.reference_z
        self.reference_z = z
        stamp = self.get_clock().now().to_msg()
        for drone, state, mocap in samples:
            if drone.landing_cutoff:
                continue
            clearance = max(state.position[2], mocap[2]) - drone.ground_z
            if drone.phase == 'velocity_descending' and clearance <= self.landing_stop_height:
                drone.landing_cutoff, drone.phase = True, 'stopping'
                drone.stop_publisher.publish(Twist())
                self.get_logger().info(
                    f'{drone.spec.name}: clearance={clearance:.3f} m <= '
                    f'landing_stop_height={self.landing_stop_height:.3f} m; '
                    'velocity stream stopped, sending zero thrust for final touchdown')
                continue
            target_z = self.target_height(drone, z)
            target_xy, velocity_xy = self.horizontal_reference(drone, now)
            reference_velocity = np.array([
                *velocity_xy, (target_z - self.target_height(drone, previous_z)) / dt])
            target = np.array([*target_xy, target_z])
            landing = drone.phase == 'velocity_descending'
            approach_weight, clearance = 0.0, 0.0
            if landing:
                clearance = max(state.position[2], mocap[2]) - drone.ground_z
                fraction_near_ground = float(np.clip(
                    1.0 - clearance / self.landing_approach_height, 0.0, 1.0))
                approach_weight = fraction_near_ground ** 2 * (3.0 - 2.0 * fraction_near_ground)
                # Fade position tracking into a nonzero descent speed, without
                # switching off feedback or discarding the learned height trim.
                reference_velocity[2] = ((1.0 - approach_weight) * reference_velocity[2]
                                         - approach_weight * self.landing_speed)
                target[2] = mocap[2] + (1.0 - approach_weight) * (target_z - mocap[2])
            gains = np.array([self.velocity_kp_xy, self.velocity_kp_xy, self.velocity_kp_z])
            velocity = (reference_velocity + gains * (target - mocap)
                        + self.velocity_damping * (reference_velocity - state.velocity))
            # The velocity interface bypasses the onboard position integrator.
            # Keep a bounded height-error integral through hover and descent to
            # reject small steady offsets. Do not wind it up into speed limits.
            height_error = target[2] - mocap[2]
            integral_step = self.velocity_ki_z * height_error * dt
            if landing:
                # A fixed small downward command can stall above the floor.
                # Integrate measured velocity error to compensate that bias.
                integral_step += (approach_weight * self.landing_velocity_ki
                                  * (reference_velocity[2] - state.velocity[2]) * dt)
                if (clearance <= min(self.height_tolerance, self.landing_touchdown_tolerance)
                        and np.linalg.norm(state.velocity)
                        <= min(self.stationary_speed, self.landing_speed / 2)):
                    integral_step = 0.0  # Avoid winding up against confirmed contact.
            integral = float(np.clip(
                drone.vertical_integral + integral_step,
                -self.max_vertical_integral, self.max_vertical_integral))
            requested_z = velocity[2] + integral
            if not ((requested_z > self.max_vertical_speed and integral_step > 0)
                    or (requested_z < -self.max_vertical_speed and integral_step < 0)):
                drone.vertical_integral = integral
            if landing:
                # Leave enough distance to brake toward the contact speed.
                # Integral trim remains outside this nominal speed envelope so
                # it can reject a persistent velocity offset near the floor.
                braking_speed = math.sqrt(self.landing_speed ** 2
                                          + 2.0 * self.landing_max_acceleration
                                          * max(clearance, 0.0))
                velocity[2] = max(velocity[2], -braking_speed)
            velocity[2] += drone.vertical_integral
            xy_speed = float(np.linalg.norm(velocity[:2]))
            if xy_speed > self.max_horizontal_speed:
                velocity[:2] *= self.max_horizontal_speed / xy_speed
            velocity[2] = np.clip(velocity[2], -self.max_vertical_speed, self.max_vertical_speed)
            if landing:
                step = self.landing_max_acceleration * dt
                velocity[2] = np.clip(velocity[2], drone.last_vertical_command - step,
                                      drone.last_vertical_command + step)
            yaw_error = (drone.yaw_deg - state.attitude_deg[2] + 180.0) % 360.0 - 180.0
            message = VelocityWorld()
            message.vel.x, message.vel.y, message.vel.z = (float(value) for value in velocity)
            # Both local server backends forward this field as firmware deg/s.
            message.yaw_rate = float(np.clip(self.yaw_kp * yaw_error,
                                             -self.max_yaw_rate, self.max_yaw_rate))
            message.header.frame_id, message.header.stamp = self.frame_id, stamp
            drone.last_vertical_command = float(velocity[2])
            drone.velocity_publisher.publish(message)
        self.last_velocity_command = time.monotonic()
        if now >= self.next_flight_report_at:
            details = '; '.join(
                f'{drone.spec.name}: z={state.position[2]:.3f}, ' +
                (f'mocap z={mocap[2]:.3f}, ' if self.use_mocap else '') +
                f'clearance={max(state.position[2], mocap[2]) - drone.ground_z:.3f}, '
                f'vz={state.velocity[2]:.3f}, cmd vz={drone.last_vertical_command:.3f}, '
                f'I={drone.vertical_integral:.3f}' for drone, state, mocap in samples)
            self.get_logger().info(
                f'Velocity flight: reference z={z:.3f} m, '
                f'progress={fraction:.1%}, pace={self.progress_scale:.2f}, '
                f'Z lag={error:.3f} m, spread={spread:.3f} m; '
                f'{details} (Z in m; velocities and I correction in m/s)')
            self.next_flight_report_at = now + 1.0

    def wait_for_enter(self, input_stream=None):
        """After preflight, keep RViz and readiness checks live until Enter.

        ROS launch gives child nodes a stdin pipe without forwarding keyboard
        input. Read the inherited controlling terminal instead. Tests may supply
        a pipe explicitly without opening the user's terminal.
        """
        close_input = input_stream is None
        if close_input:
            try:
                fd = os.open('/dev/tty', os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
                input_stream = os.fdopen(fd, 'rb', buffering=0)
            except OSError as error:
                raise RuntimeError(
                    'Keyboard start requires an interactive terminal; run ros2 launch '
                    'from a terminal. No flight was started.') from error
        self.get_logger().info(
            'All drones passed preflight. Inspect their live positions in RViz, then '
            'press ENTER in this launch terminal to start flight. Ctrl-C cancels.')
        waiting_since, report_at = None, 0.0
        try:
            while True:
                # Handle temporary ground readiness here. Flight monitoring and
                # explicit sensor/supervisor faults keep their fatal behavior.
                self.pump(monitor=False)
                try:
                    self.monitor()
                    ready = True
                except GroundReadinessPending as error:
                    ready = False
                    now = time.monotonic()
                    if waiting_since is None:
                        waiting_since = now
                    if now - waiting_since >= self.preflight_timeout:
                        raise RuntimeError(
                            f'Ground readiness did not recover within '
                            f'{self.preflight_timeout:g} s; no flight was started: {error}') from error
                    if now >= report_at:
                        self.get_logger().warning(
                            f'Takeoff paused; waiting for ground readiness: {error}. '
                            'ENTER is ignored until all drones are ready.')
                        report_at = now + 2.0
                if ready and waiting_since is not None:
                    self.get_logger().info(
                        'All drones ready again with stable state history. '
                        'Press ENTER to start flight. Ctrl-C cancels.')
                    waiting_since, report_at = None, 0.0
                if not select.select([input_stream], [], [], 0.0)[0]:
                    continue
                try:
                    data = os.read(input_stream.fileno(), 1024)
                except BlockingIOError:
                    continue
                if not data:
                    raise RuntimeError('Keyboard input closed; no flight was started')
                if b'\n' in data or b'\r' in data:
                    if not ready:
                        self.get_logger().info(
                            'ENTER ignored while takeoff is paused; press ENTER again '
                            'after all drones are ready.')
                        continue
                    self.get_logger().info('ENTER received; checking readiness before takeoff')
                    return
        finally:
            if close_input:
                input_stream.close()

    def wait_for_escape(self, input_stream=None):
        """Keep the finished RViz preview live until a single Esc key is pressed."""
        close_input, attributes = input_stream is None, None
        if close_input:
            fd = os.open('/dev/tty', os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
            input_stream = os.fdopen(fd, 'rb', buffering=0)
        try:
            fd = input_stream.fileno()
            if os.isatty(fd):
                attributes = termios.tcgetattr(fd)
                tty.setcbreak(fd)
            self.get_logger().info(
                'Experiment finished. Inspect the trajectory trails in RViz, then press ESC '
                f'in this launch terminal to save and exit: {self.experiment.directory}')
            while True:
                self.pump(monitor=False)
                if not select.select([input_stream], [], [], 0.0)[0]:
                    continue
                try:
                    data = os.read(fd, 1024)
                except BlockingIOError:
                    continue
                if not data:
                    raise InterruptedError('Keyboard input closed after experiment')
                if data == b'\x1b':
                    return
        finally:
            if attributes is not None:
                termios.tcsetattr(input_stream.fileno(), termios.TCSADRAIN, attributes)
            if close_input:
                input_stream.close()

    def sensors(self, drone):
        """Return state, control position and supervisor; use estimator position without mocap."""
        try:
            state = drone.reader.snapshot(self.state_timeout)
            position = (drone.mocap.snapshot(self.mocap_timeout) if self.use_mocap
                        else state.position)
            info = drone.supervisor.snapshot()
            drone.supervisor.check_faults(info)
            if state.frame_id and state.frame_id != self.frame_id:
                raise RuntimeError(f'Estimator frame {state.frame_id} differs from {self.frame_id}')
            if (self.use_mocap
                    and np.linalg.norm(state.position - position) > self.mocap_tolerance):
                disagreement = float(np.linalg.norm(state.position - position))
                raise RuntimeError(
                    f'Estimator position disagrees with mocap ({disagreement:.3f} m)')
            if np.max(np.abs(state.attitude_deg[:2])) > 30:
                raise RuntimeError('Roll/pitch exceeds 30 degrees')
            return state, position, info
        except RuntimeError as error:
            raise StateEstimateUnavailable(f'{drone.spec.name}: {error}') from error

    def monitor(self):
        pending = []
        for drone in self.drones:
            state, mocap, info = self.sensors(drone)
            initial = np.asarray(drone.spec.initial_position)
            center_xy = self.horizontal_monitor_center(drone)
            if np.linalg.norm(state.position[:2] - center_xy) > self.horizontal_tolerance:
                raise RuntimeError(f'{drone.spec.name}: horizontal position left its flight column')
            if not initial[2] - 0.1 <= state.position[2] <= drone.flight_height + 0.3:
                raise RuntimeError(f'{drone.spec.name}: altitude left the flight envelope')
            if drone.phase in ('ground', 'arming'):
                estimator_error = float(np.linalg.norm(state.position - initial))
                mocap_error = float(np.linalg.norm(mocap - initial))
                speed = float(np.linalg.norm(state.velocity))
                failures = []
                if estimator_error > self.initial_position_tolerance:
                    failures.append(
                        f'estimator position error={estimator_error:.4f} m > '
                        f'initial_position_tolerance={self.initial_position_tolerance:.4f} m')
                if self.use_mocap and mocap_error > self.initial_position_tolerance:
                    failures.append(
                        f'mocap position error={mocap_error:.4f} m > '
                        f'initial_position_tolerance={self.initial_position_tolerance:.4f} m')
                if speed > self.stationary_speed:
                    failures.append(
                        f'estimated speed={speed:.4f} m/s > '
                        f'stationary_speed={self.stationary_speed:.4f} m/s')
                if info & SupervisorReader.FLYING:
                    failures.append('firmware reports FLYING=1 before takeoff')
                # During motor spin-up, firmware can report ARMED before CAN_FLY.
                arming_in_progress = drone.phase == 'arming' and info & SupervisorReader.ARMED
                firmware_waiting = (not info & (SupervisorReader.CAN_ARM | SupervisorReader.CAN_FLY)
                                    and not arming_in_progress)
                if firmware_waiting and drone.phase != 'ground':
                    failures.append('firmware is not ready: CAN_ARM=0 and CAN_FLY=0')
                if failures:
                    def xyz(values):
                        return '[' + ', '.join(f'{value:.4f}' for value in values) + ']'

                    flags = ', '.join(
                        f'{name}={int(bool(info & getattr(SupervisorReader, name)))}'
                        for name in ('CAN_ARM', 'ARMED', 'AUTO_ARM', 'CAN_FLY', 'FLYING'))
                    now = time.monotonic()
                    mocap_detail = (
                        f'/poses[{drone.spec.name}]: xyz={xyz(mocap)} m, '
                        f'initial_error={mocap_error:.4f} m, '
                        f'age={now - drone.mocap.received_at:.3f} s; '
                        if self.use_mocap else '')
                    raise RuntimeError(
                        f'{drone.spec.name}: waiting drone is no longer ready at initial position '
                        f'(phase={drone.phase}, frame={self.frame_id}); '
                        f'failed checks: {"; ".join(failures)}; '
                        f'initial_xyz={xyz(initial)} m; '
                        f'{drone.reader.topic}: xyz={xyz(state.position)} m, '
                        f'initial_error={estimator_error:.4f} m, '
                        f'velocity_xyz={xyz(state.velocity)} m/s, '
                        f'speed={speed:.4f} m/s, age={now - state.received_at:.3f} s; '
                        f'{mocap_detail}'
                        f'{drone.supervisor.topic}: info=0x{info:04X} ({flags}), '
                        f'age={now - drone.supervisor.received_at:.3f} s')
                # Keep collecting distinct state samples during a temporary
                # firmware readiness pause. Readiness flags do not invalidate
                # fresh position history; real sample gaps still reset the
                # window in StationaryWindow.append().
                drone.window.append(state)
                if firmware_waiting:
                    pending.append(
                        f'{drone.spec.name}: firmware readiness pending '
                        f'(CAN_ARM=0, CAN_FLY=0, info=0x{info:04X})')
                    continue
                ready, detail = drone.window.assess(
                    drone.spec.initial_position, self.initial_position_tolerance,
                    self.max_position_spread, self.max_position_drift, self.stationary_speed)
                if not ready:
                    if drone.phase == 'ground':
                        pending.append(f'{drone.spec.name}: {detail}')
                        continue
                    raise RuntimeError(
                        f'{drone.spec.name}: waiting estimator is unstable; {detail}')
            if (drone.phase in ('ascending', 'hovering', 'rotating', 'returning', 'velocity_descending')
                    and not info & SupervisorReader.ARMED):
                raise RuntimeError(f'{drone.spec.name}: firmware is no longer armed')
            height_error = abs(state.position[2] - drone.flight_height)
            if drone.phase in ('hovering', 'rotating', 'returning') and height_error > 2 * self.height_tolerance:
                raise RuntimeError(f'{drone.spec.name}: hover altitude changed unexpectedly')
        if pending:
            # Check every drone before waiting: a later drone's real fault must
            # not be hidden by an earlier drone's temporary readiness change.
            raise GroundReadinessPending('; '.join(pending))

    def pump(self, recovery=False, monitor=True):
        if not rclpy.ok() or (self.stop_requested and not recovery):
            raise InterruptedError('Swarm mission interrupted')
        rclpy.spin_once(self, timeout_sec=0.01)
        if (self.monitor_enabled and monitor and not recovery
                and time.monotonic() >= self.next_monitor_at):
            self.monitor()
            self.next_monitor_at = time.monotonic() + 0.02

    def wait(self, seconds, recovery=False, monitor=True):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.pump(recovery=recovery, monitor=monitor)

    def call(self, client, request, recovery=False, timeout=None):
        return self.call_batch([(client, request)], recovery=recovery, timeout=timeout)[0]

    def call_batch(self, requests, recovery=False, timeout=None):
        """Submit the entire batch before waiting for any service responses."""
        requests = list(requests)
        deadline = time.monotonic() + (self.service_timeout if timeout is None else timeout)
        while missing := [client.srv_name for client, _ in requests
                          if not client.service_is_ready()]:
            if time.monotonic() >= deadline:
                raise RuntimeError('Services unavailable: ' + ', '.join(missing))
            self.pump(recovery=recovery)
        pending = []
        try:
            for client, request in requests:
                if self.stop_requested and not recovery:
                    raise InterruptedError('Swarm mission interrupted')
                pending.append((client, client.call_async(request)))
            while True:
                waiting, results = [], []
                for client, future in pending:
                    if not future.done():
                        waiting.append(client.srv_name)
                    else:
                        result = future.result()
                        if result is None:
                            raise RuntimeError(f'Service failed: {client.srv_name}')
                        results.append(result)
                if not waiting:
                    return results
                if time.monotonic() >= deadline:
                    raise RuntimeError('Services timed out: ' + ', '.join(waiting))
                self.pump(recovery=recovery)
        finally:
            for client, future in pending:
                if not future.done():
                    client.remove_pending_request(future)

    def wait_until(self, predicate, timeout, description, recovery=False, settle=None):
        deadline, stable_since = time.monotonic() + timeout, None
        settle = self.SETTLE_DURATION if settle is None else settle
        while time.monotonic() < deadline:
            self.pump(recovery=recovery)
            try:
                ready = predicate()
            except StateEstimateUnavailable:
                ready = False
            if ready:
                stable_since = time.monotonic() if stable_since is None else stable_since
                if time.monotonic() - stable_since >= settle:
                    return
            else:
                stable_since = None
        raise RuntimeError(f'Timed out: {description() if callable(description) else description}')

    def preflight(self):
        deadline, report_at = time.monotonic() + self.preflight_timeout, 0.0
        issues = {}
        while time.monotonic() < deadline:
            # Drain subscriptions continuously, but assess the complete swarm at
            # 50 Hz instead of repeating array statistics after every DDS callback.
            self.wait(0.02, monitor=False)
            issues, details = {}, {}
            for drone in self.drones:
                name = drone.spec.name
                try:
                    state, mocap, info = self.sensors(drone)
                    if (info & SupervisorReader.FLYING
                            or not info & (SupervisorReader.CAN_ARM | SupervisorReader.CAN_FLY)):
                        raise StateEstimateUnavailable('Firmware is not ready for takeoff')
                    if (np.linalg.norm(mocap - drone.spec.initial_position)
                            > self.initial_position_tolerance):
                        raise StateEstimateUnavailable(
                            ('Mocap' if self.use_mocap else 'Estimator') +
                            ' is away from configured initial_position')
                except StateEstimateUnavailable as error:
                    drone.window.clear()
                    issues[name] = str(error)
                    continue
                drone.window.append(state)
                ready, detail = drone.window.assess(
                    drone.spec.initial_position, self.initial_position_tolerance,
                    self.max_position_spread, self.max_position_drift, self.stationary_speed)
                missing = [key for key, client in drone.clients.items()
                           if not client.service_is_ready()]
                if drone.velocity_publisher.get_subscription_count() == 0:
                    missing.append('cmd_velocity_world subscriber')
                details[name] = detail
                if missing or not ready:
                    issues[name] = f'waiting for services: {missing}' if missing else detail
            if not issues:
                for drone in self.drones:
                    start = np.median([s.position for s in drone.window.samples], axis=0)
                    drone.hold_xy = tuple(float(value) for value in start[:2])
                    drone.ground_z = float(start[2])
                    drone.yaw_deg = float(drone.reader.snapshot(self.state_timeout).attitude_deg[2])
                    if drone.ground_z + self.landing_approach_height >= self.takeoff_height:
                        raise RuntimeError(
                            f'Preflight failed; no takeoffs: {drone.spec.name}: '
                            f'lowest takeoff_height={self.takeoff_height:.3f} m is too close to '
                            f'measured ground z={drone.ground_z:.3f} m for '
                            f'landing_approach_height={self.landing_approach_height:.3f} m')
                    self.get_logger().info(
                        f'{drone.spec.name}: preflight passed; target z={drone.flight_height:.3f} m; '
                        f'{details[drone.spec.name]}')
                self.monitor_enabled = True
                return
            if time.monotonic() >= report_at:
                self.get_logger().info('Preflight waiting: ' + '; '.join(
                    f'{name}: {issue}' for name, issue in issues.items()))
                report_at = time.monotonic() + 2.0
        raise RuntimeError('Preflight failed; no takeoffs: ' + '; '.join(
            f'{name}: {issue}' for name, issue in issues.items()))

    def takeoff_all(self):
        self.monitor()
        for drone in self.drones:
            drone.phase, drone.arm_requested = 'arming', True
        self.call_batch((drone.clients['notify_setpoints_stop'], NotifySetpointsStop.Request())
                        for drone in self.drones)
        started = time.monotonic()
        self.call_batch((drone.clients['arm'], Arm.Request(arm=True)) for drone in self.drones)

        def armed():
            required = SupervisorReader.ARMED | SupervisorReader.CAN_FLY
            for drone in self.drones:
                info = drone.supervisor.snapshot(newer_than=started)
                drone.supervisor.check_faults(info)
                if info & required != required:
                    return False
            return True

        self.wait_until(armed, self.phase_timeout, 'swarm arming', settle=0.0)
        self.monitor()
        self.get_logger().info(
            'Velocity-controlled ascent to assigned altitude layers '
            f'({self.takeoff_duration:g} s reference; individual feedback, no shared slowdown)')
        for drone in self.drones:
            # Every drone may receive a setpoint before an interruption is observed.
            drone.phase, drone.takeoff_requested = 'ascending', True
            drone.touchdown_confirmed = False
            drone.landing_cutoff = False
            drone.vertical_integral = 0.0
        self.last_velocity_command = None
        self.follow_height_profile(max(drone.ground_z for drone in self.drones),
                                   self.takeoff_height, self.takeoff_duration)
        for drone in self.drones:
            drone.phase = 'hovering'

    def follow_height_profile(self, start_z, end_z, duration, landing=False):
        started = time.monotonic()
        self.trajectory_started = started
        self.height_trajectory = (start_z, end_z, duration)
        self.trajectory_elapsed, self.reference_z, self.progress_scale = 0.0, start_z, 1.0
        self.publish_velocity_setpoints()

        def status():
            self.positions_ready(end_z)
            goal = 'all drones touchdown' if landing else 'all drones reaching assigned altitude layers'
            return (f'{goal}; '
                    f'trajectory progress={self.trajectory_elapsed / duration:.1%}, '
                    f'reference z={self.reference_z:.3f} m; ' + '; '.join(self.position_issues))

        if landing:
            def landed():
                for drone in self.drones:
                    drone.touchdown_confirmed = self.touchdown(drone, at_ground=True)
                return all(drone.touchdown_confirmed for drone in self.drones)

            self.wait_until(landed, duration + self.phase_timeout, status)
        else:
            self.wait_until(lambda: self.trajectory_elapsed >= duration,
                            duration + self.phase_timeout, status, settle=0.0)
            if end_z > start_z:
                self.get_logger().info(
                    'Climb reference complete; holding the target until all enabled '
                    'drones settle before the shared hover')
            self.wait_for_height(end_z)
        self.get_logger().info(
            f'Height profile {start_z:.3f} -> {end_z:.3f} m completed in '
            f'{time.monotonic() - started:.2f} s (nominal {duration:g} s)')

    def positions_ready(self, height):
        issues, estimated_heights, mocap_heights = [], [], []
        for drone in self.drones:
            state, mocap, _ = self.sensors(drone)
            target_z = self.target_height(drone, height)
            estimated_heights.append(float(state.position[2] - target_z))
            mocap_heights.append(float(mocap[2] - target_z))
            height_error = max(abs(state.position[2] - target_z), abs(mocap[2] - target_z))
            xy_error = max(np.linalg.norm(state.position[:2] - drone.hold_xy),
                           np.linalg.norm(mocap[:2] - drone.hold_xy))
            speed = float(np.linalg.norm(state.velocity))
            landing = drone.phase == 'velocity_descending' or drone.landing_cutoff
            height_limit = (min(self.height_tolerance, self.landing_touchdown_tolerance)
                            if landing else self.height_tolerance)
            speed_limit = (min(self.stationary_speed, self.landing_speed / 2)
                           if landing else self.stationary_speed)
            if (height_error > height_limit or xy_error > self.position_tolerance
                    or speed > speed_limit):
                issues.append(
                    f'{drone.spec.name}: estimator z={state.position[2]:.3f} m, ' +
                    (f'mocap z={mocap[2]:.3f} m, ' if self.use_mocap else '') +
                    f'height error={height_error:.3f} m '
                    f'(limit {height_limit:.3f}), XY error={xy_error:.3f} m '
                    f'(limit {self.position_tolerance:.3f}), speed={speed:.3f} m/s '
                    f'(limit {speed_limit:.3f}), '
                    f'cmd vz={drone.last_vertical_command:.3f} m/s, '
                    f'I correction={drone.vertical_integral:.3f} m/s')
        sources = [('estimator', estimated_heights)]
        if self.use_mocap:
            sources.append(('mocap', mocap_heights))
        for source, heights in sources:
            spread = max(heights) - min(heights)
            if spread > self.max_altitude_spread:
                issues.append(f'{source} altitude error spread={spread:.3f} m '
                              f'> max_altitude_spread={self.max_altitude_spread:.3f} m')
        self.position_issues = issues
        return not issues

    def wait_for_height(self, height):
        self.wait_until(
            lambda: self.positions_ready(height), self.phase_timeout,
            lambda: 'all drones reaching assigned altitude layers; ' +
            '; '.join(self.position_issues))
        self.get_logger().info('All drones settled at their assigned altitude layers')

    def touchdown(self, drone, at_ground=False):
        state, mocap, _ = self.sensors(drone)
        minimum = drone.ground_z - 0.1
        maximum = drone.ground_z + min(self.height_tolerance, self.landing_touchdown_tolerance)
        speed_limit = min(self.stationary_speed, self.landing_speed / 2)
        if not at_ground:
            # Recovery uses the onboard landing service's positive target offset.
            maximum = drone.ground_z + self.land_height + min(self.height_tolerance, 0.02)
            speed_limit = self.stationary_speed
        return (minimum <= state.position[2] <= maximum
                and minimum <= mocap[2] <= maximum
                and np.linalg.norm(state.velocity) <= speed_limit)

    def stop_and_disarm_all(self, drones, recovery=False):
        for drone in drones:
            drone.phase = 'stopping'
        started = time.monotonic()
        while time.monotonic() - started < self.MOTOR_STOP_TIMEOUT:
            for drone in drones:
                drone.stop_publisher.publish(Twist())
            self.wait(0.02, recovery=recovery)
            stopped = True
            for drone in drones:
                try:
                    info = drone.supervisor.snapshot(
                        newer_than=started + self.MOTOR_STOP_MIN_DURATION)
                except StateEstimateUnavailable:
                    stopped = False
                    continue
                drone.supervisor.check_faults(info)
                if info & SupervisorReader.FLYING:
                    stopped = False
                else:
                    drone.takeoff_requested = False
            if stopped:
                self.call_batch(((drone.clients['arm'], Arm.Request(arm=False))
                                 for drone in drones), recovery=recovery)
                for drone in drones:
                    drone.arm_requested, drone.phase = False, 'landed'
                    self.get_logger().info(
                        f'{drone.spec.name}: landed, motors stopped, disarm sent')
                return
        raise RuntimeError('Firmware did not confirm all motors stopped: ' +
                           ', '.join(drone.spec.name for drone in drones if drone.takeoff_requested))

    def stop_velocity_stream(self, recovery=False):
        self.height_trajectory = None
        if self.last_velocity_command is not None:
            # Let queued topic commands drain before relaxing firmware priority.
            # Retry the remaining delay if the normal handoff was interrupted.
            remaining = self.SETPOINT_HANDOFF_DELAY - (
                time.monotonic() - self.last_velocity_command)
            if remaining > 0:
                self.wait(remaining, recovery=recovery)

    def land_all(self):
        self.get_logger().info(
            'Velocity-controlled descent to each measured ground height '
            f'({self.descent_duration:g} s time-driven reference); '
            f'blended final approach at {self.landing_speed:.3f} m/s, '
            f'stop each velocity stream at {self.landing_stop_height:.3f} m clearance; '
            f'vertical command acceleration <= {self.landing_max_acceleration:.3f} m/s^2')
        for drone in self.drones:
            drone.phase = 'velocity_descending'
        self.follow_height_profile(self.takeoff_height,
                                   max(drone.ground_z for drone in self.drones),
                                   self.descent_duration, landing=True)
        for drone in self.drones:
            drone.touchdown_confirmed = True
        self.get_logger().info(
            'All drones at measured ground; stopping motors and waiting for firmware confirmation')
        self.stop_velocity_stream()
        self.stop_and_disarm_all(self.drones)

    def recover(self):
        """Request all necessary landings first, then clean up confirmed touchdowns."""
        self.stop_velocity_stream(recovery=True)
        airborne = [drone for drone in self.drones
                    if drone.takeoff_requested and not drone.touchdown_confirmed
                    and not drone.landing_cutoff]
        if airborne:
            self.get_logger().error(
                'Mission stopped; requesting onboard landings for active drones')
        for drone in airborne:
            drone.phase = 'descending'
            try:
                self.call(drone.clients['notify_setpoints_stop'], NotifySetpointsStop.Request(),
                          recovery=True, timeout=2.0)
                self.call(drone.clients['land'], Land.Request(
                    height=drone.ground_z + self.land_height,
                    duration=Duration(seconds=self.land_duration).to_msg()),
                    recovery=True, timeout=2.0)
            except Exception as error:
                self.get_logger().error(
                    f'{drone.spec.name}: recovery landing request failed: {error}')
        for drone in self.drones:
            try:
                if drone.takeoff_requested:
                    self.wait_until(
                        lambda: self.touchdown(
                            drone, at_ground=drone.touchdown_confirmed or drone.landing_cutoff),
                        self.land_duration + self.phase_timeout,
                        f'{drone.spec.name} recovery touchdown', recovery=True)
                    if drone.landing_cutoff:
                        drone.touchdown_confirmed = True
                    self.stop_and_disarm_all([drone], recovery=True)
                elif drone.arm_requested and self.touchdown(drone):
                    self.call(drone.clients['arm'], Arm.Request(arm=False),
                              recovery=True, timeout=2.0)
                    drone.arm_requested = False
            except Exception as error:
                self.get_logger().error(
                    f'{drone.spec.name}: recovery incomplete ({error}); '
                    'touchdown/motor shutdown not confirmed')

    def after_takeoff(self):
        self.get_logger().info(f'All drones at height; hovering for {self.hover_duration:g} s')
        self.wait(self.hover_duration)

    def run(self):
        status, error_message = 'completed', None
        try:
            self.preflight()
            self.wait_for_enter()
            self.monitor()
            self.experiment.start({
                'position_feedback': 'mocap' if self.use_mocap else 'state_estimate',
                'parameters': {name: parameter.value for name, parameter
                               in self.get_parameters_by_prefix('').items()},
                'inventory': self.inventory_config,
                'measured_ground_z_m': {drone.spec.name: drone.ground_z for drone in self.drones},
                'assigned_flight_z_m': {drone.spec.name: drone.flight_height for drone in self.drones},
            })
            self.recording_publisher.publish(Bool(data=True))
            self.takeoff_all()
            self.after_takeoff()
            self.land_all()
            self.monitor_enabled = False
            self.get_logger().info('Swarm mission complete; RViz positions and trails remain active')
        except BaseException as error:
            status = 'interrupted' if isinstance(error, (InterruptedError, KeyboardInterrupt)) else 'failed'
            error_message = str(error)
            if rclpy.ok():
                self.recover()
            raise
        finally:
            self.record_state_samples()
            self.experiment.finish(status, error_message, final_state={
                drone.spec.name: {'phase': drone.phase, 'arm_requested': drone.arm_requested,
                                  'takeoff_requested': drone.takeoff_requested,
                                  'touchdown_confirmed': drone.touchdown_confirmed}
                for drone in self.drones})
            if rclpy.ok():
                self.recording_publisher.publish(Bool(data=False))


def main(args=None, node_type=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node, handlers = None, {}
    failed = False
    try:
        node = (node_type or SwarmTakeoffLand)()

        def request_stop(signum, frame):
            node.stop_requested = True

        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, request_stop)
        node.run()
        node.wait_for_escape()
    except (InterruptedError, KeyboardInterrupt):
        pass
    except Exception as error:
        failed = True
        if node is not None:
            node.get_logger().error(str(error))
        else:
            raise
    finally:
        if node is not None:
            try:
                node.save_experiment()
            except Exception as error:
                failed = True
                node.get_logger().error(f'Could not save experiment: {error}')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
    if failed:
        raise SystemExit(1)
