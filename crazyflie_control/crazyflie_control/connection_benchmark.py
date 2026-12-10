"""Live state traffic from an existing Crazyflie server; no recording."""

from collections import deque
import math
from pathlib import Path
import signal
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from crazyflie_interfaces.msg import LogDataGeneric, VelocityWorld
from crazyflie_interfaces.srv import Arm, NotifySetpointsStop
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
import yaml

from .lib.connection_stats import connection_inventory, radio_summary, StateRate
from .lib.state_estimate import decode_state, StateEstimateUnavailable
from .lib.supervisor import SupervisorReader


class ConnectionBenchmark(Node):
    MOTOR_STOP_MIN_DURATION = 2.2

    def __init__(self, **kwargs):
        super().__init__('connection_benchmark', **kwargs)
        defaults = {'crazyflies_yaml_file': '', 'state_log_rate_hz': 50.0,
                    'sample_count': 3, 'state_timeout': 0.3, 'refresh_hz': 5.0, 'gui': True,
                    'send_zero_velocity': True, 'command_rate_hz': 50.0, 'frame_id': 'mocap',
                    'arm_drones': False, 'props_removed': False, 'arm_timeout': 5.0}
        self.settings = {key: self.declare_parameter(key, value).value
                         for key, value in defaults.items()}
        for key in ('state_log_rate_hz', 'state_timeout', 'refresh_hz', 'command_rate_hz', 'arm_timeout'):
            if not math.isfinite(self.settings[key]) or self.settings[key] <= 0:
                raise ValueError(f'{key} must be finite and positive')
        if self.settings['arm_drones'] and not (
                self.settings['send_zero_velocity'] and self.settings['props_removed']):
            raise ValueError('arm_drones requires send_zero_velocity:=true and props_removed:=true; '
                             'armed zero world velocity generates motor thrust')
        with Path(self.settings['crazyflies_yaml_file']).expanduser().open() as file:
            self.drones = connection_inventory(yaml.safe_load(file))
        self.lock = threading.Lock()
        self.started_at = time.monotonic()
        self.trackers = {drone.name: StateRate(
            self.started_at, self.settings['sample_count'], self.settings['state_timeout'])
                         for drone in self.drones}
        self.subscriptions_kept = [self.create_subscription(
            LogDataGeneric, f'/{drone.name}/state_estimate',
            lambda message, name=drone.name: self.receive(name, message),
            qos_profile_sensor_data) for drone in self.drones]
        self.command_timer = None
        self.command_publishers, self.supervisors, self.handoff_clients = {}, {}, {}
        self.arm_clients, self.stop_publishers = {}, {}
        self.commanded_names = set()
        self.arm_requested_names = set()
        self.armed_bench_active, self.armed_bench_error = False, None
        self.exit_requested = threading.Event()
        self.commands_enabled = self.settings['send_zero_velocity']
        self.traffic_status = 'passive; zero commands disabled'
        if self.commands_enabled:
            self.traffic_status = 'zero commands paused; waiting for disarmed supervisor feedback'
            for drone in self.drones:
                name = drone.name
                self.supervisors[name] = SupervisorReader(self, name)
                self.command_publishers[name] = self.create_publisher(
                    VelocityWorld, f'/{name}/cmd_velocity_world', 1)
                self.handoff_clients[name] = self.create_client(
                    NotifySetpointsStop, f'/{name}/notify_setpoints_stop')
                if self.settings['arm_drones']:
                    self.arm_clients[name] = self.create_client(Arm, f'/{name}/arm')
                    self.stop_publishers[name] = self.create_publisher(Twist, f'/{name}/cmd_vel_legacy', 1)
            self.command_timer = self.create_timer(
                1 / self.settings['command_rate_hz'], self.publish_zero_velocity)
            mode = ('ARMED bench with propellers removed; zero thrust and disarm on exit'
                    if self.settings['arm_drones'] else 'DISARMED traffic load; no automatic arming')
            self.get_logger().info(
                f'{mode}. Requires fresh supervisor logs (server minimal_logging:=false). '
                'Use send_zero_velocity:=false when observing a flight.')

    def _wait(self, predicate, description, recovery=False):
        deadline, detail = time.monotonic() + self.settings['arm_timeout'], ''
        while rclpy.ok(context=self.context):
            if self.exit_requested.is_set() and not recovery:
                raise InterruptedError('Benchmark interrupted')
            try:
                if predicate():
                    return
            except StateEstimateUnavailable as error:
                detail = str(error)
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Timed out: {description}; {detail}')
            # Subscriptions/services are handled by the receiver executor thread.
            time.sleep(0.02)
        raise RuntimeError(f'ROS shut down while waiting for {description}')

    def _call_batch(self, requests, description, recovery=False):
        requests = list(requests)
        self._wait(lambda: all(client.service_is_ready() for client, _ in requests),
                   f'{description} services', recovery=recovery)
        pending = [client.call_async(request) for client, request in requests]
        self._wait(lambda: all(future.done() for future in pending), description, recovery=recovery)
        for future in pending:
            if future.result() is None:
                raise RuntimeError(f'{description}: missing service response')

    def start_armed_bench(self):
        if not self.settings['arm_drones']:
            return
        self.get_logger().warning(
            'Starting ARMED zero-velocity bench: propellers must be removed; '
            'the velocity controller produces motor thrust even at vz=0.')

        def ready():
            now = time.monotonic()
            with self.lock:
                states_ready = all(
                    len(tracker.fresh_times) >= self.settings['sample_count']
                    and tracker.last_fresh is not None
                    and now - tracker.last_fresh <= self.settings['state_timeout']
                    for tracker in self.trackers.values())
            for name, reader in self.supervisors.items():
                info = reader.snapshot()
                reader.check_faults(info)
                if info & SupervisorReader.FLYING:
                    raise RuntimeError(f'{name}: already flying; armed bench refused')
                if not info & (SupervisorReader.CAN_ARM | SupervisorReader.CAN_FLY):
                    return False
            return states_ready

        self.traffic_status = 'armed bench: waiting for stationary firmware/state feedback'
        self._wait(ready, 'bench readiness')
        self._call_batch(((client, NotifySetpointsStop.Request())
                          for client in self.handoff_clients.values()), 'setpoint handoff')
        started = time.monotonic()
        # Track every requested drone even if a batch response or arming times out.
        self.arm_requested_names.update(self.arm_clients)
        self.traffic_status = 'armed bench: arming all enabled drones'
        self._call_batch(((client, Arm.Request(arm=True))
                          for client in self.arm_clients.values()), 'bench arming')

        def armed():
            required = SupervisorReader.ARMED | SupervisorReader.CAN_FLY
            for reader in self.supervisors.values():
                info = reader.snapshot(newer_than=started)
                reader.check_faults(info)
                if info & required != required:
                    return False
            return True

        self._wait(armed, 'fresh armed/CAN_FLY feedback for all drones')
        self.armed_bench_active = True
        self.get_logger().info('All enabled drones confirmed armed; starting zero-velocity traffic')

    def publish_zero_velocity(self):
        if not self.commands_enabled:
            return
        armed_mode = self.settings['arm_drones']
        if armed_mode and not self.armed_bench_active:
            return
        # Check the complete swarm before publishing anything. Zero world
        # velocity still activates a velocity controller on an armed drone.
        for name, reader in self.supervisors.items():
            try:
                info = reader.snapshot()
                if armed_mode:
                    reader.check_faults(info)
                    if not info & SupervisorReader.ARMED:
                        raise StateEstimateUnavailable(f'{name}: no longer armed')
            except RuntimeError as error:
                self.traffic_status = f'zero commands paused: {error}'
                if armed_mode:
                    self.armed_bench_error = str(error)
                    self.commands_enabled = False
                return
            if not armed_mode and info & (SupervisorReader.ARMED | SupervisorReader.FLYING):
                self.traffic_status = f'zero commands paused: {name} armed/flying; disarm before bench'
                return
        stamp = self.get_clock().now().to_msg()
        for name, publisher in self.command_publishers.items():
            message = VelocityWorld()  # All velocity components and yaw_rate are zero.
            message.header.stamp, message.header.frame_id = stamp, self.settings['frame_id']
            publisher.publish(message)
            self.commanded_names.add(name)
        mode = 'ARMED bench' if armed_mode else 'disarmed load'
        self.traffic_status = f"{mode}: zero velocity {self.settings['command_rate_hz']:g} Hz/drone"

    def _stop_armed_bench(self):
        names = sorted(self.arm_requested_names)
        started = time.monotonic()
        self.get_logger().info('Stopping armed bench: sending zero thrust, then disarming all drones')

        def motors_stopped():
            for name in names:
                self.stop_publishers[name].publish(Twist())
            if time.monotonic() - started < self.MOTOR_STOP_MIN_DURATION:
                return False
            return all(not self.supervisors[name].snapshot(
                newer_than=started + self.MOTOR_STOP_MIN_DURATION) & SupervisorReader.FLYING
                       for name in names)

        try:
            self._wait(motors_stopped, 'bench motors stopped', recovery=True)
        except RuntimeError as error:
            self.get_logger().warning(f'{error}; still requesting bench disarm')
        disarm_started = time.monotonic()
        self._call_batch(((self.arm_clients[name], Arm.Request(arm=False)) for name in names),
                         'bench disarming', recovery=True)

        def disarmed():
            return all(not self.supervisors[name].snapshot(newer_than=disarm_started)
                       & (SupervisorReader.ARMED | SupervisorReader.FLYING) for name in names)

        self._wait(disarmed, 'fresh disarmed feedback for all bench drones', recovery=True)
        self.arm_requested_names.clear()
        self.get_logger().info('All bench drones confirmed disarmed, motors stopped')

    def stop_command_traffic(self):
        self.commands_enabled = False
        self.armed_bench_active = False
        if self.command_timer is not None:
            self.command_timer.cancel()
        if not rclpy.ok(context=self.context):
            return
        if not self.commanded_names and not self.arm_requested_names:
            return
        # Receiver executor remains alive during cleanup. Drain the final topic
        # commands before releasing their firmware priority for future missions.
        time.sleep(0.1)
        if self.arm_requested_names:
            try:
                self._stop_armed_bench()
            except RuntimeError as error:
                self.get_logger().error(f'Armed bench cleanup unconfirmed: {error}')
        pending = []
        for name in self.commanded_names:
            try:
                info = self.supervisors[name].snapshot()
            except StateEstimateUnavailable:
                continue
            client = self.handoff_clients[name]
            if not info & (SupervisorReader.ARMED | SupervisorReader.FLYING) and client.service_is_ready():
                pending.append(client.call_async(NotifySetpointsStop.Request()))
        deadline = time.monotonic() + 1.0
        while any(not future.done() for future in pending) and time.monotonic() < deadline:
            time.sleep(0.01)

    def receive(self, name, message):
        now = time.monotonic()
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9 if stamp_ns else 0.0
        try:
            decode_state(message.values, now)
            malformed = False
        except ValueError:
            malformed = True
        with self.lock:
            self.trackers[name].add(now, message.timestamp, stale=abs(age) > self.settings['state_timeout'],
                                    malformed=malformed)

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            rows = {name: tracker.snapshot(now, self.settings['state_log_rate_hz'], 0.9)
                    for name, tracker in self.trackers.items()}
            seen = sum(tracker.last_fresh is not None for tracker in self.trackers.values())
        elapsed = now - self.started_at
        ready = all(row['sample_count'] >= self.settings['sample_count'] for row in rows.values())
        return {'stage': 'live' if ready else 'collecting',
                'seen': seen, 'elapsed_s': elapsed, 'sample_count': self.settings['sample_count'],
                'traffic_status': self.traffic_status,
                'expected_hz': self.settings['state_log_rate_hz'], 'drones': rows,
                'radios': radio_summary(self.drones, rows, self.settings['state_log_rate_hz'])}


class Dashboard:
    def __init__(self, drones):
        self.drones = drones
        self.gui = True
        self.closed = False
        self.history = deque()
        if self.gui:
            import matplotlib.pyplot as plt
            if 'agg' == plt.get_backend().lower():
                raise RuntimeError('No Matplotlib GUI backend. Use gui:=false for terminal statistics.')
            self.figure, self.axes = plt.subplots(2, 2, figsize=(15, 10), constrained_layout=True)
            self.figure.canvas.mpl_connect('key_press_event', self._key)
            self.figure.canvas.mpl_connect('close_event', lambda event: self.close())
            plt.show(block=False)

    def _key(self, event):
        if event.key == 'escape':
            self.close()

    def close(self):
        self.closed = True

    def pump(self):
        if self.gui:
            import matplotlib.pyplot as plt
            plt.pause(0.05)
        else:
            time.sleep(0.05)

    def draw(self, snapshot):
        from matplotlib import colormaps
        colors = {radio['radio']: colormaps['tab10'](radio['radio'] % 10)
                  for radio in snapshot['radios']}
        for axis in self.axes.flat:
            axis.clear()
        states = snapshot['drones']
        names = [drone.name for drone in self.drones]
        top, radio_axis, history_axis, table_axis = self.axes.flat
        x = list(range(len(names)))
        top.bar(x, [states[name]['received_hz'] for name in names],
                color='none', edgecolor='gray', label='All arrivals')
        top.bar(x, [states[name]['fresh_hz'] for name in names], width=0.55,
                color=[colors[drone.radio] for drone in self.drones], label='Fresh states')
        top.axhline(snapshot['expected_hz'], color='black', linestyle='--', label='Target')
        top.set_xticks(x, [f'{drone.name}\nR{drone.radio}' for drone in self.drones], fontsize=8)
        top.set_ylabel('States / second')
        top.set_title(f"Each enabled drone — last {snapshot['sample_count']} fresh samples")
        top.legend(fontsize=8)
        radios = snapshot['radios']
        rx = list(range(len(radios)))
        radio_axis.bar(rx, [row['expected_hz'] for row in radios],
                       color='none', edgecolor='gray', label='Target sum')
        radio_axis.bar(rx, [row['fresh_hz'] for row in radios], width=0.55,
                       color=[colors[row['radio']] for row in radios], label='Fresh sum')
        radio_axis.set_xticks(rx, [f"R{row['radio']} · {row['drones']} drones\n"
                                  f"healthy {row['healthy']}/{row['drones']} · "
                                  f"slowest {row['min_drone_hz']:.1f} Hz\n"
                                  f"max gap {row['max_gap_ms']:.0f} ms · timeouts {row['timeout_gaps']}"
                                  for row in radios], fontsize=9)
        radio_axis.set_ylabel('Sum of state rates (Hz)')
        radio_axis.set_title('USB dongles — grouped by radio:// index')
        radio_axis.legend(fontsize=8)
        self.remember(snapshot)
        for row in radios:
            index = row['radio']
            history_axis.plot([entry[0] for entry in self.history],
                              [entry[1][index] for entry in self.history],
                              color=colors[index], label=f'R{index}')
        history_axis.axhline(snapshot['expected_hz'], color='black', linestyle='--')
        history_axis.set(xlabel='Time since monitor started (s)', ylabel='Mean Hz per drone',
                         title='Last 5 minutes — each dongle')
        history_axis.set_ylim(bottom=0, top=max(snapshot['expected_hz'],
                             max(value for _, values in self.history for value in values.values())) * 1.1)
        history_axis.legend(fontsize=8)
        history_axis.grid(alpha=0.2)
        table_axis.axis('off')

        def fmt(value):
            return '—' if value is None else f'{value:.1f}'

        rows = [[drone.name, f'R{drone.radio}', fmt(states[drone.name]['fresh_hz']),
                 fmt(states[drone.name]['target_percent']), fmt(states[drone.name]['age_ms']),
                 fmt(states[drone.name]['last_gap_ms']), fmt(states[drone.name]['max_gap_ms']),
                 str(states[drone.name]['timeout_gaps'])] for drone in self.drones]
        table = table_axis.table(cellText=rows, colLabels=[
            'Drone', 'USB', 'Hz', '% target', 'Age ms', 'Last gap ms', 'Max gap ms', 'Timeouts'],
                                 cellLoc='center', loc='center', bbox=[0, 0, 1, 0.93])
        table.auto_set_font_size(False)
        table.set_fontsize(max(6, min(10, 170 / (len(rows) + 1))))
        for index, drone in enumerate(self.drones, 1):
            color = '#def4df' if states[drone.name]['healthy'] else '#fff0d5'
            for column in range(8):
                table[index, column].set_facecolor(color)
        table_axis.set_title('Fresh state gaps; max gap and timeouts persist for this run')
        self.figure.suptitle(
            f"Connection traffic · {snapshot['stage']} · "
            f"seen {snapshot['seen']}/{len(names)} · "
            f"last {snapshot['sample_count']} samples · elapsed {snapshot['elapsed_s']:.1f}s\n"
            f"{snapshot['traffic_status']} · ESC / close window to exit.",
            fontsize=12)
        if self.gui:
            self.figure.canvas.draw_idle()

    def remember(self, snapshot):
        t = snapshot['elapsed_s']
        if not self.history or t > self.history[-1][0]:
            self.history.append((t, {row['radio']: row['fresh_hz'] / row['drones']
                                     for row in snapshot['radios']}))
        while self.history and self.history[0][0] < t - 300:
            self.history.popleft()


def main(args=None):
    # Keep ROS alive for zero-thrust/disarm cleanup after Esc, Ctrl-C or SIGTERM.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = executor = worker = dashboard = None
    stop, exit_requested = threading.Event(), threading.Event()
    handlers = {}

    def request_stop(signum, frame):
        exit_requested.set()

    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, request_stop)
        node = ConnectionBenchmark()
        node.exit_requested = exit_requested
        if node.settings['gui']:
            try:
                dashboard = Dashboard(node.drones)
            except Exception as error:
                node.get_logger().warning(f'Chart unavailable: {error}; using terminal output')
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)

        def receive_loop():
            try:
                while not stop.is_set() and rclpy.ok(context=node.context):
                    executor.spin_once(timeout_sec=0.1)
            except ExternalShutdownException:
                pass

        worker = threading.Thread(target=receive_loop, daemon=True)
        worker.start()
        node.start_armed_bench()
        next_update = 0.0
        while (rclpy.ok(context=node.context) and not exit_requested.is_set()
               and not node.armed_bench_error and (dashboard is None or not dashboard.closed)):
            if time.monotonic() >= next_update:
                snapshot = node.snapshot()
                if dashboard is not None:
                    dashboard.draw(snapshot)
                else:
                    drones = ' | '.join(f"{name}: {row['fresh_hz']:.1f} Hz, "
                                        f"age={row['age_ms'] if row['age_ms'] is not None else -1:.0f} ms, "
                                        f"max={row['max_gap_ms']:.0f} ms, timeouts={row['timeout_gaps']}"
                                        for name, row in snapshot['drones'].items())
                    radios = ' | '.join(
                        f"R{row['radio']}: {row['fresh_hz']:.1f} Hz total, "
                        f"slowest {row['min_drone_hz']:.1f} Hz"
                        for row in snapshot['radios'])
                    node.get_logger().info(snapshot['traffic_status'] + ' || ' + drones + ' || ' + radios)
                next_update = time.monotonic() + 1 / node.settings['refresh_hz']
            if dashboard is not None:
                dashboard.pump()
            else:
                time.sleep(0.05)
        if node.armed_bench_error:
            node.get_logger().error(f'Armed bench stopped: {node.armed_bench_error}')
    except (KeyboardInterrupt, InterruptedError, ExternalShutdownException):
        pass
    except RuntimeError as error:
        if node is not None:
            node.get_logger().error(str(error))
        else:
            raise
    finally:
        try:
            if node is not None:
                node.stop_command_traffic()
        finally:
            stop.set()
            if worker is not None:
                worker.join(timeout=1)
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            for signum, handler in handlers.items():
                signal.signal(signum, handler)


if __name__ == '__main__':
    main()
