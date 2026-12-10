"""Run the common check -> takeoff -> track -> land sequence for enabled drones.

This file is a library, with no standalone executable. Calling run() on a
SwarmFlightBase instance waits for telemetry and firmware readiness, records
ground heights, arms all enabled drones, climbs vertically, tracks targets,
then descends and disarms after motor-stop confirmation. The base trajectory
hovers at the takeoff targets. Subclasses replace trajectory() for moving paths
and create_tracking_controller() for a different tracking controller.

FlightOptions defaults are takeoff_height=0.5 m above each measured ground,
takeoff_duration=3 s, tracking_duration=5 s, land_duration=3 s, and
control_rate_hz=20 Hz. ROS parameters override these Python defaults.
crazyflies_yaml_file selects enabled drones; it must match the running server.
frame_id must match the estimator frame (default 'mocap'). command_mode selects
velocity or body-rate/thrust control; body_rate requires the C++ server backend.
state_timeout limits telemetry age; horizontal_radius limits XY drift during
takeoff only; max_horizontal_speed/max_vertical_speed limit velocity commands.

The run_flight() wrapper keeps ROS alive on Ctrl-C so recovery can request
onboard landings. Failures trigger recovery attempts; saved firmware settings
are restored only for drones confirmed no longer airborne.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, fields
from pathlib import Path
from types import FrameType
import math
import signal
import sys
import time

import numpy as np
from numpy.typing import ArrayLike
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from crazyflie_interfaces.srv import Arm, Land, NotifySetpointsStop
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.client import Client
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future

from .configuration import RATE_PARAMETERS
from .drone_interface import DroneInterface
from .flight_leds import FlightLeds
from .flight_control import (
    BodyRateCommand, BodyRatePIDController, CommandMode, Controller, DroneState,
    TargetState, VelocityCommand, VelocityPDController, smooth_line,
)
from .state_estimate import StateEstimateUnavailable
from .supervisor import SupervisorReader as Supervisor
from .swarm_support import swarm_inventory


Trajectory = Callable[[float, dict[str, DroneState]], dict[str, TargetState]]
ServiceRequest = (Arm.Request | Land.Request | NotifySetpointsStop.Request
                  | GetParameters.Request | SetParameters.Request)
ServiceResponse = (Arm.Response | Land.Response | NotifySetpointsStop.Response
                   | GetParameters.Response | SetParameters.Response)
ServiceCall = tuple[Client, ServiceRequest]


@dataclass(frozen=True)
class FlightOptions:
    """Defaults can be supplied in Python or overridden by ROS parameters."""

    # Desired height above each drone's measured ground (m).
    takeoff_height: float = 0.5

    # Time allocated to the smooth ascent reference (s).
    takeoff_duration: float = 3.0

    # Tracking time for the fixed point or full square, excluding takeoff/landing (s).
    tracking_duration: float = 5.0

    # Requested descent duration for normal and recovery landings (s).
    land_duration: float = 3.0

    # How often each drone receives a new control command (Hz).
    control_rate_hz: float = 20.0

    # Maximum age of an accepted state estimate (s).
    state_timeout: float = 0.35

    # Maximum arming wait and extra landing timeout (s).
    phase_timeout: float = 5.0

    # Maximum wait for a ROS service or its response (s).
    service_timeout: float = 5.0

    # Ground clearance threshold for switching to zero thrust (m).
    touchdown_height: float = 0.04

    # Maximum XY drift from the measured starting position during takeoff only (m).
    horizontal_radius: float = 0.3

    # Maximum horizontal command speed (m/s).
    max_horizontal_speed: float = 1.0

    # Maximum ascent or descent command speed (m/s).
    max_vertical_speed: float = 1.0

    # Maximum yaw rate in velocity command mode (rad/s).
    max_yaw_rate: float = math.pi / 2

    # Maximum allowed rate on each body axis (rad/s).
    max_body_rate: float = math.pi

    # Maximum raw firmware thrust command (0..60000).
    max_thrust_pwm: float = 60000.0


class SwarmFlightBase(Node):
    """Usable defaults; extend trajectories, tracking controllers, or command filtering.

    create_tracking_controller(drone) customizes tracking only; takeoff and land
    use the default controller for command_mode. trajectory(t, states) returns
    one TargetState per drone. share_tracking_controller reuses one tracking
    controller, with any history indexed by state.drone_name.
    """

    PREFLIGHT_TIMEOUT = 15.0  # s, wait for telemetry and command interfaces
    CONTROL_TIMEOUT = 0.15  # s, maximum control gap or computation delay
    MOTOR_STOP_MIN_DURATION = 2.2  # s, allow the firmware flying flag to clear
    MOTOR_STOP_TIMEOUT = 6.0  # s, wait for fresh motor-stop confirmation

    def __init__(
        self, *, command_mode: CommandMode = 'velocity',
        share_tracking_controller: bool = False,
        options: FlightOptions | None = None,
        crazyflies_yaml_file: str | Path | None = None,
        node_name: str = 'swarm_flight',
        parameter_overrides: list[Parameter] | None = None,
    ) -> None:
        """Initialize ROS interfaces and flight settings for the enabled drones.

        Args:
            command_mode: Command format, either 'velocity' or 'body_rate'.
            share_tracking_controller: Reuse one tracking controller across drones.
            options: Flight defaults; individual ROS parameters override them.
            crazyflies_yaml_file: Inventory path; defaults to the packaged YAML.
            node_name: ROS node name.
            parameter_overrides: ROS parameter overrides passed to the node.
        """
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        self.command_mode = self.declare_parameter('command_mode', command_mode).value
        if self.command_mode not in ('velocity', 'body_rate'):
            raise ValueError('command_mode must be velocity or body_rate')
        # Share only tracking; takeoff/landing keep independent default controllers.
        self.share_tracking_controller: bool = self.declare_parameter(
            'share_tracking_controller', share_tracking_controller).value
        defaults = options or FlightOptions()
        self.options = FlightOptions(**{
            f.name: float(self.declare_parameter(f.name, float(getattr(defaults, f.name))).value)
            for f in fields(FlightOptions)})
        self._validate_options()
        self.period = 1 / self.options.control_rate_hz  # s between command updates
        # World frame shared by the estimator and velocity commands.
        self.frame_id = self.declare_parameter('frame_id', 'mocap').value
        default_inventory = (Path(get_package_share_directory('crazyflie_control')) /
                             'config/crazyflie_single_marker.yaml')
        inventory_path = self.declare_parameter(
            'crazyflies_yaml_file', str(crazyflies_yaml_file or default_inventory)).value
        with open(inventory_path, encoding='utf-8') as stream:
            inventory = swarm_inventory(yaml.safe_load(stream))
        # Only enabled inventory entries receive commands.
        self.drones: dict[str, DroneInterface] = {spec.name: DroneInterface(
            self, spec, self.command_mode, self.options.state_timeout) for spec in inventory}
        self.get_parameters_client = self.create_client(
            GetParameters, '/crazyflie_server/get_parameters')
        self.set_parameters_client = self.create_client(
            SetParameters, '/crazyflie_server/set_parameters')
        self.flight_leds = FlightLeds(self, self.drones, self.set_parameters_client)
        # Current flight step and a stop request from SIGINT/SIGTERM.
        self.phase, self.stop_requested = 'ground', False
        self._recovering = False  # keep cleanup running after Ctrl-C
        # Takeoff targets anchor both the fixed-point and square trajectories.
        self.tracking_start: dict[str, TargetState] = {}

    # Public mission API -------------------------------------------------

    def create_tracking_controller(self, drone: DroneInterface) -> Controller:
        """Return the controller used during tracking; override to customize it.

        Args:
            drone: Drone being configured, or the first drone when sharing.

        Returns:
            The drone's default controller, or a new default controller if shared.
        """
        if self.share_tracking_controller:
            return self._create_default_controller(drone)
        # Without customization, reuse the default and preserve its history.
        assert drone.default_controller is not None
        return drone.default_controller

    def trajectory(self, t: float, states: dict[str, DroneState]) -> dict[str, TargetState]:
        """Return takeoff hold targets; override to generate a moving trajectory.

        Args:
            t: Elapsed tracking time in seconds.
            states: Current states keyed by drone name; unused by this default.

        Returns:
            One target per drone, keyed by name, from self.tracking_start.
        """
        return self.tracking_start

    def filter_commands(
        self, states: dict[str, DroneState], commands: dict[str, VelocityCommand | BodyRateCommand],
    ) -> dict[str, VelocityCommand | BodyRateCommand]:
        """Process the swarm's commands together before publishing them.

        Args:
            states: Current states keyed by drone name.
            commands: Validated controller outputs for drones still being controlled.

        Returns:
            Commands with the same keys as the input; unchanged by default.
            Returned commands are checked again before publishing.
        """
        return commands

    def check(self) -> None:
        """Wait for ready interfaces, capture ground states, and prepare controllers.

        Raises:
            RuntimeError: Readiness times out or a flight safety check fails.
        """
        self._set_phase('preflight')

        def ready() -> bool:
            """Return whether telemetry, firmware, interfaces, and inputs are ready."""
            try:
                states = self._checked_states()
                for name, drone in self.drones.items():
                    info = drone.supervisor.snapshot()
                    if info & Supervisor.FLYING or not info & (Supervisor.CAN_ARM | Supervisor.CAN_FLY):
                        raise StateEstimateUnavailable(f'{name}: firmware not ready')
                    if (not all(c.service_is_ready() for c in drone.clients.values())
                            or drone.command_publisher.get_subscription_count() == 0
                            or drone.rate_publisher.get_subscription_count() == 0):
                        return False
                    for controller in (drone.default_controller, drone.controller):
                        if controller is not None:
                            self._check_controller_state(drone, states[name], controller)
            except StateEstimateUnavailable:
                return False
            return True

        self._wait_until(ready, self.PREFLIGHT_TIMEOUT, 'Preflight readiness')
        for drone in self.drones.values():
            drone.ground_state = drone.snapshot()
        self._prepare_controllers()
        self._wait_until(ready, self.PREFLIGHT_TIMEOUT, 'Controller inputs')

    def takeoff(self) -> None:
        """Arm all drones, confirm firmware readiness, and follow a smooth ascent.

        Store the final ascent targets in self.tracking_start for tracking.
        """
        self._set_phase('arming')
        self._checked_states()
        started = time.monotonic()  # only accept arming feedback newer than this
        for drone in self.drones.values():
            # Keep sending zero thrust while firmware confirms arming.
            drone.arm_requested = drone.stopping = True
        self._call_many([(d.clients['arm'], Arm.Request(arm=True)) for d in self.drones.values()])

        def armed() -> bool:
            """Return whether fresh firmware feedback permits every drone to fly."""
            for drone in self.drones.values():
                try:
                    info = drone.supervisor.snapshot(newer_than=started)
                except StateEstimateUnavailable:
                    return False
                drone.supervisor.check_faults(info)
                required = Supervisor.ARMED | Supervisor.CAN_FLY
                if info & required != required:
                    return False
            return True

        self._wait_until(armed, self.options.phase_timeout, 'Firmware arming confirmation')
        states = self._checked_states()
        start = {name: self._hold(state.position, state.attitude_rpy[2])
                 for name, state in states.items()}
        end = {name: self._hold(
            [*state.position[:2], self.drones[name].ground_state.position[2] + self.options.takeoff_height],
            state.attitude_rpy[2]) for name, state in states.items()}
        for drone in self.drones.values():
            drone.stopping, drone.airborne = False, True
        self.flight_leds.set_active(True)
        self._set_phase('takeoff')
        self._execute(self.options.takeoff_duration, lambda t, _: {
            name: smooth_line(t, start[name], end[name], self.options.takeoff_duration)
            for name in self.drones})
        self.tracking_start = end

    def track(self) -> None:
        """Follow trajectory() for tracking_duration seconds, preserving PID trim."""
        self._copy_pid_history(to_tracking=True)
        self._set_phase('track')
        self._execute(self.options.tracking_duration, self.trajectory)

    def land(self) -> None:
        """Descend to measured ground, confirm motor stops, and disarm all drones."""
        if self.phase == 'track':
            self._copy_pid_history(to_tracking=False)
        start = {name: self._hold(s.position, s.attitude_rpy[2])
                 for name, s in self._checked_states().items()}
        # A reference just below the floor keeps descent active near contact.
        end = {name: self._hold(
            [*start[name].position[:2], drone.ground_state.position[2] - 0.05], start[name].yaw)
            for name, drone in self.drones.items()}
        self._set_phase('land')
        self._execute(self.options.land_duration, lambda t, _: {
            name: smooth_line(t, start[name], end[name], self.options.land_duration)
            for name in self.drones})
        self._stop_and_disarm(list(self.drones.values()))
        self._set_phase('landed')
        self._restore_landed_leds()

    def run(self) -> None:
        """Run preflight, takeoff, tracking, and landing with recovery on failure.

        Attempt firmware parameter restoration on exit. Mission exceptions are
        re-raised after recovery is attempted.
        """
        try:
            self.check()
            self.takeoff()
            self.track()
            self.land()
        except BaseException:
            self._recover()
            raise
        finally:
            # Never restore firmware flight modes while a landing is unconfirmed.
            self._restore_parameters()

    # Shared control loop and checks ------------------------------------

    def _copy_pid_history(self, *, to_tracking: bool) -> None:
        """Copy per-drone PID history to preserve thrust trim across phases.

        Args:
            to_tracking: Copy default history to tracking if True, or back if False.
        """
        for drone in self.drones.values():
            source, target = drone.default_controller, drone.controller
            if not to_tracking:
                source, target = target, source
            if (source is not target and isinstance(source, BodyRatePIDController)
                    and isinstance(target, BodyRatePIDController)):
                target.history[drone.name].copy_state_from(source.history[drone.name])

    def _execute(self, duration: float, trajectory: Trajectory) -> None:
        """Run the control loop for a flight phase while processing ROS callbacks.

        Args:
            duration: Reference duration in seconds. Landing may continue until
                touchdown, subject to phase_timeout.
            trajectory: Callable taking phase time in seconds and current states,
                and returning targets keyed by drone name. Time is capped at duration.

        Raises:
            RuntimeError: Control stalls or landing exceeds its timeout.
        """
        # Monotonic times: phase origin, previous update, and next deadline.
        started = previous = next_tick = time.monotonic()
        while True:
            next_tick = max(next_tick + self.period, time.monotonic())
            self._wait(max(0.0, next_tick - time.monotonic()))
            # Drain pending state and supervisor callbacks before control.
            for _ in range(2 * len(self.drones)):
                rclpy.spin_once(self, timeout_sec=0.0)
            now = time.monotonic()
            dt = now - previous  # actual seconds since the previous update
            if dt > self.CONTROL_TIMEOUT:
                raise RuntimeError('Control loop stalled')
            states = self._checked_states()
            # Hold the last reference if touchdown takes longer than planned.
            targets = trajectory(min(now - started, duration), states)
            self._send_commands(states, targets, dt, now)
            if self.phase == 'land':
                if all(d.stopping for d in self.drones.values()):
                    return
                if now - started > duration + self.options.phase_timeout:
                    raise RuntimeError('Landing timed out before touchdown')
            elif now - started >= duration:
                return
            previous = now

    def _send_commands(
        self, states: dict[str, DroneState], targets: dict[str, TargetState],
        dt: float, started: float,
    ) -> None:
        """Compute, filter, validate, and publish one control update for the swarm.

        Args:
            states: Current states keyed by drone name.
            targets: Desired states keyed by drone name.
            dt: Actual time since the previous control update, in seconds.
            started: Monotonic timestamp before trajectory computation, used to
                enforce the computation deadline.
        """
        commands = {}  # validate all controller outputs before publishing
        for name, drone in self.drones.items():
            if drone.stopping:
                continue
            state, target = states[name], targets[name]
            if self.phase == 'land' and self._touchdown(drone, state):
                drone.stopping = True
                drone.zero_thrust()
                continue
            self._check_position(drone, target.position)
            # Custom controllers run only during tracking, including hovering.
            controller = drone.controller if self.phase == 'track' else drone.default_controller
            self._check_controller_state(drone, state, controller)
            commands[name] = self._checked_command(controller.compute(state, target, dt))
        filtered = self.filter_commands(states, commands.copy())
        if filtered.keys() != commands.keys():
            raise ValueError('Command filter must return the same drone names')
        commands = {name: self._checked_command(command) for name, command in filtered.items()}
        if time.monotonic() - started > self.CONTROL_TIMEOUT:
            raise RuntimeError('Trajectory/controller blocked the control loop')
        self._check_running()
        self._checked_states()  # reject stale output after a slow controller
        for name, command in commands.items():
            self.drones[name].publish(command)

    def _checked_states(self) -> dict[str, DroneState]:
        """Return fresh states keyed by name after firmware, frame, and bounds checks.

        Raises:
            StateEstimateUnavailable: Required telemetry is missing or stale.
            RuntimeError: Firmware faults, frame mismatch, or flight bounds fail.
        """
        states = {}
        for name, drone in self.drones.items():
            state, info = drone.snapshot(), drone.supervisor.snapshot()
            drone.supervisor.check_faults(info)
            if state.frame_id and state.frame_id != self.frame_id:
                raise RuntimeError(f'{name}: unexpected estimator frame {state.frame_id}')
            if drone.ground_state is not None:
                self._check_position(drone, state.position)
            if drone.airborne and not drone.stopping:
                required = Supervisor.ARMED | Supervisor.CAN_FLY
                if info & required != required:
                    raise RuntimeError(f'{name}: firmware no longer permits flight')
            states[name] = state
        return states

    def _check_position(self, drone: DroneInterface, position: np.ndarray) -> None:
        """Reject positions outside the allowed bounds relative to measured ground.

        Args:
            drone: Drone providing the ground reference.
            position: Measured or target XYZ position in world-frame meters.

        Raises:
            RuntimeError: Height is out of bounds, or XY drift exceeds the
                takeoff radius during takeoff.
        """
        delta = position - drone.ground_state.position
        if ((self.phase == 'takeoff' and np.linalg.norm(delta[:2]) > self.options.horizontal_radius)
                or not -0.1 <= delta[2] <= self.options.takeoff_height + 0.5):
            raise RuntimeError(f'{drone.name}: position/target outside flight bounds')

    def _check_controller_state(
        self, drone: DroneInterface, state: DroneState, controller: Controller,
    ) -> None:
        """Check that the state contains every field required by the controller.

        Args:
            drone: Drone identified in any error message.
            state: State supplied to the controller.
            controller: Controller declaring its required state fields.

        Raises:
            StateEstimateUnavailable: A required field is missing or None.
        """
        for field in controller.required_state_fields:
            if getattr(state, field, None) is None:
                raise StateEstimateUnavailable(f'{drone.name}: controller requires {field}')

    def _checked_command(
        self, command: VelocityCommand | BodyRateCommand,
    ) -> VelocityCommand | BodyRateCommand:
        """Validate command type and limits before publishing.

        Args:
            command: Controller or filter output in the selected command mode.

        Returns:
            A speed- and yaw-limited velocity command, or the accepted body-rate
            command unchanged. Body-rate and thrust limit violations are rejected.

        Raises:
            ValueError: Yaw is non-finite, or body-rate/thrust limits are violated.
            TypeError: The command type does not match self.command_mode.
        """
        p = self.options
        if self.command_mode == 'velocity' and isinstance(command, VelocityCommand):
            if not math.isfinite(command.yaw_rate):
                raise ValueError('Non-finite yaw command')
            velocity = command.velocity.copy()
            xy_speed = np.linalg.norm(velocity[:2])
            if xy_speed > p.max_horizontal_speed:
                velocity[:2] *= p.max_horizontal_speed / xy_speed
            velocity[2] = np.clip(velocity[2], -p.max_vertical_speed, p.max_vertical_speed)
            return VelocityCommand(velocity, float(np.clip(command.yaw_rate, -p.max_yaw_rate, p.max_yaw_rate)))
        if self.command_mode == 'body_rate' and isinstance(command, BodyRateCommand):
            if (np.max(np.abs(command.angular_velocity)) > p.max_body_rate
                    or not math.isfinite(command.thrust_pwm)
                    or not 0 <= command.thrust_pwm <= p.max_thrust_pwm):
                raise ValueError('Body-rate/thrust command outside limits')
            return command
        raise TypeError(f'Controller output does not match command_mode={self.command_mode}')

    def _validate_options(self) -> None:
        """Raise ValueError for non-finite, non-positive, or inconsistent settings."""
        for f in fields(FlightOptions):
            value = getattr(self.options, f.name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{f.name} must be finite and positive')
        if not 20 <= self.options.control_rate_hz <= 100:
            raise ValueError('control_rate_hz must be between 20 and 100 Hz')
        if not self.options.touchdown_height < self.options.takeoff_height:
            raise ValueError('takeoff_height must exceed touchdown_height')
        if self.options.max_thrust_pwm > 60000:
            raise ValueError('max_thrust_pwm cannot exceed 60000')

    # Execution, services, firmware, and recovery ------------------------

    @staticmethod
    def _hold(position: ArrayLike, yaw: float) -> TargetState:
        """Return a stationary target with level roll and pitch.

        Args:
            position: World-frame XYZ position in meters.
            yaw: Heading in radians.
        """
        return TargetState(position, attitude_rpy=[0, 0, yaw])

    def _set_phase(self, phase: str) -> None:
        """Set and log the flight phase named by phase."""
        self.phase = phase
        self.get_logger().info(f'Flight phase: {phase} ({self.command_mode})')

    def _check_running(self) -> None:
        """Raise InterruptedError if ROS stops or a stop is requested outside recovery."""
        if not rclpy.ok():
            raise InterruptedError('ROS context stopped')
        if self.stop_requested and not self._recovering:
            raise InterruptedError('Flight interrupted')

    def _wait_until(
        self, predicate: Callable[[], bool], timeout: float,
        description: str,
    ) -> None:
        """Process callbacks until a condition holds, maintaining zero-thrust output.

        Args:
            predicate: Callable returning True when the wait should finish.
            timeout: Maximum wait in seconds.
            description: Operation name included in timeout errors.

        Raises:
            RuntimeError: The condition is not met before the deadline.
            InterruptedError: ROS stops or an interrupt cancels normal flight.
        """
        deadline = time.monotonic() + timeout
        last_zero = 0.0  # last zero-thrust publish time; avoid flooding the radio
        while True:
            self._check_running()
            if predicate():
                return
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Timed out: {description}')
            if time.monotonic() - last_zero >= self.period:
                for drone in self.drones.values():
                    if drone.stopping:
                        drone.zero_thrust()
                last_zero = time.monotonic()
            rclpy.spin_once(self, timeout_sec=self.period)

    def _wait(self, seconds: float) -> None:
        """Wait for seconds while processing callbacks and checking for interruption."""
        end = time.monotonic() + seconds
        self._wait_until(lambda: time.monotonic() >= end, seconds + self.options.phase_timeout, 'Wait')

    def _call_many(self, requests: Sequence[ServiceCall]) -> list[ServiceResponse]:
        """Issue service calls together and wait for every response.

        Args:
            requests: Ordered pairs of ROS clients and their request messages.

        Returns:
            Response messages in request order. Unfinished requests are removed
            from their clients when the method exits.

        Raises:
            RuntimeError: Service availability or responses exceed service_timeout.
        """
        self._wait_until(lambda: all(client.service_is_ready() for client, _ in requests),
                         self.options.service_timeout, 'Service availability')
        pending = [(client, client.call_async(request)) for client, request in requests]
        try:
            self._wait_until(lambda: all(future.done() for _, future in pending),
                             self.options.service_timeout, 'Service responses')
            return [future.result() for _, future in pending]
        finally:
            for client, future in pending:
                if not future.done():
                    client.remove_pending_request(future)

    def _read_parameters(self, names: list[str]) -> dict[str, int | float]:
        """Read numeric firmware parameters through the Crazyflie server.

        Args:
            names: Fully qualified server parameter names.

        Returns:
            Finite integer or floating-point values keyed by parameter name.

        Raises:
            RuntimeError: A parameter is unavailable or has a non-numeric type.
            ValueError: A returned value is non-finite.
        """
        response, = self._call_many([(self.get_parameters_client, GetParameters.Request(names=names))])
        if len(response.values) != len(names) or any(v.type not in (2, 3) for v in response.values):
            raise RuntimeError('Firmware parameters unavailable: ' + ', '.join(names))
        result = {name: v.integer_value if v.type == 2 else v.double_value
                  for name, v in zip(names, response.values)}
        if not all(math.isfinite(v) for v in result.values()):
            raise ValueError('Non-finite firmware parameter')
        return result

    def _write_parameters(self, values: dict[str, int | float]) -> None:
        """Write firmware parameters and reject incomplete or unsuccessful updates.

        Args:
            values: Fully qualified server parameter names mapped to numeric values.

        Raises:
            RuntimeError: The server rejects an update or omits a result.
        """
        response, = self._call_many([(self.set_parameters_client, SetParameters.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg() for name, value in values.items()]))])
        if len(response.results) != len(values) or any(not r.successful for r in response.results):
            raise RuntimeError('Firmware parameter update rejected')

    def _create_default_controller(self, drone: DroneInterface) -> Controller:
        """Return the default controller for the selected command mode.

        Args:
            drone: Supplies the name and thrust calibration for body-rate mode.

        Returns:
            A velocity PD controller or a body-rate PID controller configured
            for this drone.
        """
        if self.command_mode == 'velocity':
            return VelocityPDController()
        controller = BodyRatePIDController(drone.thrust_base, drone.thrust_min)
        controller.configure_drone(drone.name, drone.thrust_base, drone.thrust_min)
        return controller

    def _prepare_controllers(self) -> None:
        """Create and reset controllers, sharing the tracking instance if requested.

        In body-rate mode, require the C++ backend, read thrust calibration, save
        the original firmware rate parameters, and apply the required rate settings.
        """
        if self.command_mode == 'body_rate':
            response, = self._call_many([(self.get_parameters_client,
                                          GetParameters.Request(names=['control_backend']))])
            if len(response.values) != 1 or response.values[0].string_value != 'cpp':
                raise RuntimeError('Body-rate mode requires the C++ server backend')
        controller: Controller | None = None  # reused only when sharing is enabled
        for drone in self.drones.values():
            if self.command_mode == 'body_rate':
                prefix = f'{drone.name}.params.'
                names = [prefix + key for key in RATE_PARAMETERS]
                values = self._read_parameters(names + [prefix + 'posCtlPid.thrustBase',
                                                        prefix + 'posCtlPid.thrustMin'])
                drone.original_parameters = {name: values[name] for name in names}
                drone.thrust_base = values[prefix + 'posCtlPid.thrustBase']
                drone.thrust_min = values[prefix + 'posCtlPid.thrustMin']
            drone.default_controller = self._create_default_controller(drone)
            drone.default_controller.reset()
            if controller is None or not self.share_tracking_controller:
                controller = self.create_tracking_controller(drone)
                if controller.command_mode != self.command_mode:
                    raise ValueError(f'{drone.name}: controller command_mode mismatch')
                if controller is not drone.default_controller:
                    controller.reset()
            if (isinstance(controller, BodyRatePIDController)
                    and drone.name not in controller.history):
                controller.configure_drone(drone.name, drone.thrust_base, drone.thrust_min)
            drone.controller = controller
        if self.command_mode == 'body_rate':
            self._write_parameters({f'{d.name}.params.{key}': value
                                    for d in self.drones.values() for key, value in RATE_PARAMETERS.items()})

    def _touchdown(self, drone: DroneInterface, state: DroneState) -> bool:
        """Return whether ground clearance and vertical speed indicate touchdown.

        Args:
            drone: Drone supplying the measured ground height.
            state: Current state, with position in meters and velocity in m/s.
        """
        clearance = state.position[2] - drone.ground_state.position[2]
        return -0.1 <= clearance <= self.options.touchdown_height and abs(state.velocity[2]) <= 0.2

    def _stop_and_disarm(self, drones: Sequence[DroneInterface]) -> None:
        """Send zero thrust, wait for fresh motor-stop feedback, then disarm.

        Args:
            drones: Drones whose motors should stop before disarming.

        Raises:
            RuntimeError: Motor-stop confirmation times out or firmware faults.
        """
        started = time.monotonic()
        for drone in drones:
            drone.stopping = True

        def stopped() -> bool:
            """Return whether all selected drones report stopped after the minimum wait."""
            for drone in drones:
                try:
                    info = drone.supervisor.snapshot(newer_than=started + self.MOTOR_STOP_MIN_DURATION)
                except StateEstimateUnavailable:
                    return False
                drone.supervisor.check_faults(info)
                if info & Supervisor.FLYING:
                    return False
            return True

        self._wait_until(stopped, self.MOTOR_STOP_TIMEOUT, 'Firmware motor-stop confirmation')
        for drone in drones:
            drone.airborne = False
        self._call_many([(d.clients['arm'], Arm.Request(arm=False)) for d in drones])
        for drone in drones:
            drone.arm_requested = drone.stopping = False

    def _recover(self) -> None:
        """Attempt landing and disarming after a mission failure or interruption.

        Release low-level command priority before requesting firmware landings.
        Log individual recovery failures and keep unconfirmed drones marked airborne.
        """
        self._recovering = True
        if not rclpy.ok():
            return
        airborne = [d for d in self.drones.values() if d.airborne and not d.stopping]
        if any(d.arm_requested for d in self.drones.values()):
            self.get_logger().error('Mission stopped; recovering active drones')
        # Send every request before waiting. One missing service must not delay
        # the remaining drones until their command watchdogs expire.
        pending = self._recovery_requests([
            (d.clients['notify_setpoints_stop'], NotifySetpointsStop.Request(remain_valid_millisecs=100))
            for d in airborne])
        if airborne:
            self._wait(0.2)  # one shared delay for queued low-level commands
        pending += self._recovery_requests([
            (d.clients['land'], Land.Request(
                height=float(d.ground_state.position[2] + 0.02),
                duration=Duration(seconds=self.options.land_duration).to_msg())) for d in airborne])
        for drone in self.drones.values():
            if not drone.arm_requested:
                continue
            try:
                if drone.airborne:
                    self._wait_until(lambda: self._touchdown(drone, drone.snapshot()),
                                     self.options.land_duration + self.options.phase_timeout,
                                     f'{drone.name} recovery touchdown')
                self._stop_and_disarm([drone])
            except Exception as error:
                self.get_logger().error(f'{drone.name}: recovery unconfirmed: {error}')
        for client, future in pending:
            try:
                if not future.done():
                    client.remove_pending_request(future)
                    raise RuntimeError('No recovery service response')
                future.result()
            except Exception as error:
                self.get_logger().error(f'{client.srv_name}: {error}')
        self._restore_landed_leds()

    def _restore_landed_leds(self) -> None:
        """Restore LEDs only for drones confirmed stopped and disarmed."""
        landed = [d.name for d in self.drones.values() if not d.airborne and not d.arm_requested]
        future = self.flight_leds.set_active(False, names=landed)
        # Once all drones are safe, allow the asynchronous write to complete
        # before the node is destroyed. Never wait while a drone is airborne.
        if future is not None and len(landed) == len(self.drones):
            try:
                self._wait_until(future.done, self.options.service_timeout, 'LED restoration')
            except Exception as error:
                self.get_logger().warning(f'LED restoration unconfirmed: {error}')

    def _recovery_requests(
        self, requests: Sequence[ServiceCall],
    ) -> list[tuple[Client, Future]]:
        """Start available recovery service calls without waiting for responses.

        Args:
            requests: Pairs of ROS clients and recovery request messages.

        Returns:
            Client/future pairs for successfully issued calls. Unavailable services
            and call failures are logged so remaining requests can still be sent.
        """
        pending = []
        for client, request in requests:
            try:
                if not client.service_is_ready():
                    raise RuntimeError('Recovery service unavailable')
                pending.append((client, client.call_async(request)))
            except Exception as error:
                self.get_logger().error(f'{client.srv_name}: {error}')
        return pending

    def _restore_parameters(self) -> None:
        """Restore saved firmware parameters for drones confirmed no longer airborne.

        Log restoration failures and raise RuntimeError if no other exception
        is already being handled.
        """
        errors = []
        for drone in self.drones.values():
            if drone.original_parameters and not drone.airborne:
                try:
                    self._write_parameters(drone.original_parameters)
                    drone.original_parameters = {}
                except Exception as error:
                    errors.append(str(error))
                    self.get_logger().error(f'{drone.name}: firmware restore failed: {error}')
        if errors and sys.exc_info()[0] is None:
            raise RuntimeError('; '.join(errors))


def run_flight(node_type: Callable[[], SwarmFlightBase], args: list[str] | None = None) -> None:
    """Run a flight node and clean up its ROS context and signal handlers.

    Keep ROS alive during SIGINT/SIGTERM so recovery can use the server.

    Args:
        node_type: No-argument callable constructing the flight node.
        args: ROS initialization arguments; None uses process command-line arguments.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node, handlers = None, {}
    try:
        node = node_type()

        def request_stop(signum: int, frame: FrameType | None) -> None:
            """Flag a stop for recovery; signum and frame are unused signal arguments."""
            node.stop_requested = True

        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, request_stop)
        node.run()
    except InterruptedError:
        pass
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
