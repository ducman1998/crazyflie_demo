# crazyflie_control (ROS 2 Humble)

ROS 2 flight demos and controllers. In the body-rate demos, Python closes position,
velocity, and attitude loops and publishes rate requests plus raw thrust to
the existing Crazyswarm2 server. The demo rises 1 m relative to its measured
starting position, holds XY/yaw for 3 s, and lands. It controls one selected CF.

## Build and run

From `/home/johnvo/workspace/Crazyflie/ros2_ws`:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select crazyflie_server_cpp crazyflie_control
source install/setup.bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf3
```

In a second terminal, source the same workspace and inspect the estimator:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch crazyflie_control state_estimate_monitor.launch.py crazyflie_id:=cf3
```

Stop the monitor, then run the takeoff/hover/land mission. The mission checks
preflight automatically before arming:

```bash
ros2 launch crazyflie_control body_rate_hover_simple.launch.py crazyflie_id:=cf3
```

`crazyflie_id:=3` is also accepted. Pass the same ID to the server and demo.
The server enables exactly that inventory entry, even if `enabled: false` in
the YAML. An unknown ID fails before starting the server. These commands
start separate server and controller processes so stopping the controller
leaves the server available for its fallback landing.

Radio URIs and tracking configuration come from `config/crazyflies.yaml` and
`config/motion_capture.yaml`, based on this workspace (VRPN host
`192.168.1.141`, frame `mocap`). Examples:

```bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf1 motion_capture_host_name:=192.168.1.141
ros2 launch crazyflie_control body_rate_hover_simple.launch.py crazyflie_id:=cf1 takeoff_height:=0.5 hover_duration:=5.0
```

The body-rate demos require the C++ server backend. The server also supports
`backend:=cflib` for the other flight demos. `control_rate_hz:=100.0` changes
body-rate command frequency. Set the combined estimator
logging frequency separately on the server, for example:

```bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf3 state_log_rate_hz:=100
```

`state_log_rate_hz` defaults to 50 Hz and applies to position, attitude, and
velocity together on `/cf3/state_estimate`. Supported rates are 1, 2, 4, 5, 10,
20, 25, 50, and 100 Hz; other values are rejected to avoid backend period
truncation. For body-rate flight, use 50 or 100 Hz to match the controller rate.
The Crazyswarm2 simulator does not implement this
legacy command path and is not offered as a backend here.

The body-rate mocap guard checks the named `/poses` entry against onboard
position, in addition to estimator freshness and flight limits. These demos
always require mocap. `mocap:=false` on the server launch skips starting the
mocap node when a separate process already publishes `/poses`.

## Simplified body-rate demo

The hover launch exposes the drone ID, takeoff height,
hover duration, and controller rate. Start the C++ server in one terminal,
then the mission in another terminal with the same workspace sourced:

```bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf4
ros2 launch crazyflie_control body_rate_hover_simple.launch.py crazyflie_id:=cf4 takeoff_height:=0.5 hover_duration:=3.0
```

Launching the simplified mission automatically checks state/mocap, configures
rate mode, arms, takes off, hovers, and lands. It reads `posCtlPid.thrustBase`
and `thrustMin` from the drone. PID gains are defined by `default_pid_parameters()` in
`body_rate_control.py`, based on the local CF2 firmware; they are not queried
from the drone. Takeoff and landing durations default to 4 seconds. Safety
limits are fixed in the base class. The hover launch keeps `hover_duration`,
mapping it to the base class's `tracking_duration` parameter.
`control_rate_hz` defaults to 50 Hz and accepts 50–100 Hz. For example, append
`control_rate_hz:=100.0` to the mission launch. To receive fresh state at the
same rate, also pass `state_log_rate_hz:=100` to the server launch.

The default hover holds the requested altitude above startup ground, using the
measured XY position and yaw after takeoff. The default PID carries its integral
and derivative history from takeoff into tracking and back into landing, while
keeping separate controller objects. This preserves the thrust trim needed to
support the drone when switching phases. Custom tracking controllers keep their
own initialization and state.

The server also publishes `supervisor.info` on `/cfN/supervisor` at 10 Hz.
Preflight rejects locked, crashed, or otherwise unavailable firmware, and arming
must be confirmed by fresh onboard feedback before nonzero thrust is sent.
After touchdown, the mission keeps sending zero thrust for at least 2.2 seconds
and waits for firmware to clear its flying flag before disarming. This prevents
auto-arming firmware from re-entering its flying state and watchdog-locking
after the command stream ends. Wait for the mission to exit before relaunching it.
Restart the server after rebuilding to enable the supervisor topic. A drone that
is already locked still needs one reboot; the updated cleanup prevents this
particular lock on subsequent flights.

## Adding trajectories and controllers

The reusable `BodyRateFlight` class in `body_rate_flight.py` owns the flight
loop, checks, command sending, and PID takeoff/landing. Its `run()` is:

```python
with self._flight():
    self.takeoff()
    self.follow_trajectory(self.trajectory, self.tracking_duration)
    self.land()
```

`BodyRateHoverDemo` is a short subclass using the default stationary trajectory.
`CircleDemo` in `body_rate_circle_demo.py` overrides both `trajectory(t)` and
`create_tracking_controller()` to show where to select a trajectory generator
and controller. It reuses the existing `circle_reference()` and `PIDController`;
replace either in those methods for your experiment. Keep the inherited `move()`
unless you need extra logic per control step. Takeoff and landing use their own
base PID. Its circle passes through the measured
tracking start position and returns there, with zero reference speed and
acceleration at both ends. Yaw and altitude stay fixed. With the server running:

```bash
ros2 launch crazyflie_control body_rate_circle_demo.launch.py crazyflie_id:=cf4 takeoff_height:=0.5 circle_radius:=0.2 tracking_duration:=10.0 control_rate_hz:=50.0
```

`circle_radius` accepts finite positive radii, including 1 m and larger. Since
the circle starts at its edge, the farthest point is two radii from the start.
The circle's horizontal flight boundary therefore scales to
`2 * circle_radius + 0.75` metres from the takeoff point. The extra 0.75 m
allows for takeoff drift and tracking error. Both measured state and generated
references must stay inside this boundary. The hover demo keeps its 0.75 m
boundary. Landing holds the measured end position and yaw while descending.

Increase `tracking_duration` in proportion to the radius to maintain similar
speed. For example, a 1 m circle over 20 seconds:

```bash
ros2 launch crazyflie_control body_rate_circle_demo.launch.py crazyflie_id:=3 circle_radius:=1.0 tracking_duration:=20.0
```

A new experiment extends `BodyRateFlight` or `CircleDemo` with two hooks:

- `trajectory(t) -> Reference`: generate a reference at elapsed time `t` in
  seconds. `self.tracking_start_position` and `self.tracking_start_yaw_deg`
  are captured once after takeoff.
- `create_tracking_controller()`: construct a controller with `compute()`.
  This factory runs after thrust calibration is read, before arming, so a DL
  model can load here. The default constructs a tracking PID.

`Reference` carries world-frame `position` (m), `velocity` (m/s),
`acceleration` (m/s²), and `yaw_deg`. Velocity and acceleration default to zero.
The default PID uses position/yaw; replacement controllers can use every field.
The ROS-independent generators in `body_rate_trajectories.py` also work offline.

The controller interface is:

```python
def compute(self, current_position, current_orientation,
            current_linear_velocity, current_angular_velocity, reference, dt):
    # Return BodyRateCommand(roll_rate_deg_s, pitch_rate_deg_s, yaw_rate_deg_s, thrust_pwm).
    ...
```

The four measured inputs are three-element arrays: world position (m),
roll/pitch/yaw (degrees), world velocity (m/s), and estimated body angular
velocity `[p, q, r]` (degrees/s). `dt` is the control interval in seconds.
Body axes are x forward, y left, z up, with right-handed rotations.
Angular velocity is estimated from received attitudes rather than gyro telemetry.
`move()` forwards these inputs and the reference to the selected controller;
you can keep it unchanged when adding a model. Return `BodyRateCommand` in the
same body frame. Sign conversion and output bounds are handled internally.
Takeoff and landing always use their own PID controller.

These demos always require mocap, supervisor feedback, and the C++ backend.
Firmware parameter writes are checked for service acceptance. Interruption
handling still hands off to onboard landing, and cleanup waits for firmware
to clear its flying flag after confirmed touchdown, then disarms/restores modes.

## Other flight demos

With `server.launch.py` running, choose one mission in a second terminal:

```bash
# Renamed from hello_world: take off, hold the measured position/yaw, and land.
ros2 launch crazyflie_control takeoff_hover_land.launch.py crazyflie_id:=cf3

# Fly four rectangle edges, move to the center, and land.
ros2 launch crazyflie_control move_in_pattern.launch.py crazyflie_id:=cf3
# Without an LED-ring deck, append use_led_ring:=false.

# Fly the original world-frame waypoints and turn 90 degrees at each one.
ros2 launch crazyflie_control vel_cmd_demo.launch.py crazyflie_id:=cf3

# Velocity-controlled climb, planar CBF avoidance, altitude hold, then land.
ros2 launch crazyflie_control cbf_rviz.launch.py crazyflie_id:=cf3 rviz:=false target_position:="[1.0, -1.0]"
# Same mission with the packaged RViz displays:
ros2 launch crazyflie_control cbf_rviz.launch.py crazyflie_id:=cf3
```

Every launch accepts `crazyflie_id:=cf3` or `crazyflie_id:=3`. The renamed
`takeoff_hover_land`, `move_in_pattern`, and `vel_cmd_demo` use per-drone
services and the combined `/cfX/state_estimate` topic for feedback, including
measured velocity for the waypoint PD controller. They do not need `/cfX/pose`.
Their takeoff heights are relative to the initial ground estimate. Velocity
demo waypoints remain absolute world coordinates from the original script.
Mission settings are in the bundled `config/demos.yaml`; pass `params_file`
to use another file. Matching launch arguments override file values.

CBF defaults to goal `[2.4, -2.4]` m and absolute takeoff altitude of 1 m.
Choose an absolute mocap/world XY target with `target_position:="[1.0, -1.0]"`;
changing the target requires no source edit or rebuild. Its named obstacles
are read from `/poses` in the same frame as
`state_estimate`. Configure their names with, for example,
`obstacle_names:="[box1, box2]"`. Request landing with:

```bash
ros2 service call /cbf/land std_srvs/srv/Trigger '{}'
```

The package includes its own robot and mocap YAMLs and RViz file; none of the
launches depend on `crazyflie_test`. CBF uses `crazyflie_py` and `cvxpy`.

## Rate and thrust contract

The controller publishes `geometry_msgs/msg/Twist` on
`/cfN/cmd_vel_legacy`. **This topic does not carry SI velocity commands.**
For a desired rate in the controller's standard body frame (x forward,
y left, z up):

| Twist field | Value | Unit |
| --- | --- | --- |
| `linear.x` | pitch rate | deg/s |
| `linear.y` | roll rate | deg/s |
| `linear.z` | thrust | raw PWM, 0 to 60000 |
| `angular.z` | negative yaw-rate request | deg/s |

The C++ server maps roll from `linear.y`, pitch from negative `linear.x`, and
yaw from `angular.z`. The firmware RPYT decoder negates packet yaw. Firmware
`stabilizer.pitch` uses the inverted pitch convention; the body-rate wrapper
converts it to standard pitch before calling a tracking controller.

Before flight, the node sets and checks `stabilizer.controller=1`, disables
`flightmode.althold/poshold/posSet`, and sets
`flightmode.stabModeRoll/Pitch/Yaw=0`, as described in the
[Bitcraze parameter reference](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/params/).
It arms via `/cfN/arm` and sends a zero-thrust unlock stream.
Parameter-setting failures stop the mission.
The controller checks the server's `control_backend` identity before setup;
a backend/sign mismatch fails before arming. The C++ server forwards firmware
parameter writes within the parameter service callback, rather than relying
on an asynchronous parameter-event subscription. This acknowledges forwarding,
not firmware execution. The controller confirms firmware readiness and arming
through `/cfN/supervisor` before sending any nonzero thrust.
Original mode parameters are restored after confirmed touchdown and disarming.

**Firmware yaw limitation:** the local `controller_pid.c` directly replaces
roll/pitch rate setpoints, but integrates yaw rate into a yaw-angle target and
runs its onboard yaw-attitude PID. Thus this implements direct roll/pitch
rates plus the firmware's yaw-rate request and raw thrust. Three fully direct
body-rate axes would also require a firmware controller change. No firmware
files are modified by this package.

## State and failure handling

The body-rate controller, state monitor, and flight demos use the combined
`/cfN/state_estimate` log. The supplied server launch enables it at
50 Hz by default (`state_log_rate_hz` overrides it), with variables in this exact order:

```text
stateEstimateZ.x, stateEstimateZ.y, stateEstimateZ.z,
stabilizer.roll, stabilizer.pitch, stabilizer.yaw,
stateEstimateZ.vx, stateEstimateZ.vy, stateEstimateZ.vz
```

Indices 0–2 are position in mm, indices 3–5 are roll/pitch/yaw in degrees,
and indices 6–8 are velocity in mm/s. Position and velocity are converted to
metres and m/s. Six int16 and three float32 values fit one CRTP log packet. The reader
rejects malformed/nonfinite samples and repeated timestamps do not refresh
its timeout. It does not rely on `stateEstimateZ.quat`, which was unusable in
the ROS 1 setup. This order matches the existing `crazyflie_test` config.
The previous `/state_velocity` topic/order is no longer used.

The server also logs `supervisor.info` on `/cfN/supervisor` at 10 Hz. Missing
or unhealthy supervisor feedback cancels preflight. Fresh armed/can-fly feedback
is required after the arming request. Restart the server after rebuilding to
apply changes to its log configuration.

The server queries firmware parameter values on connect so thrust calibration
is available. If running your own server, supply that setting and the exact
combined state and supervisor logging blocks. The body-rate controller uses neither a
`crazyflie_py` API object nor a TF lookup.

Preflight requires a stable, fresh state for 1 s. During flight the node checks
state/mocap freshness, tilt, speed, XY radius, altitude, and loop stalls. PIDs
bound rates, tilt, thrust, and integral accumulation. This remains a controller
that needs flight tuning; software checks do not establish hardware stability.

On a control failure or Ctrl-C, the node stops its legacy stream, calls
`notify_setpoints_stop`, requests an onboard landing to startup ground + 4 cm,
then sends zero thrust only if fresh position and velocity confirm touchdown.
The zero-thrust stream continues until firmware clears its flying flag before
disarming and restoring modes. If touchdown is unconfirmed, onboard landing remains active and
the node sends no timed motor cut or controller-mode restore.
A rejected/unavailable fallback service
causes a per-CF emergency-stop request. This needs the server to remain running;
stopping both terminals or losing the radio prevents confirmation of landing.
The onboard landing temporarily uses the onboard position/attitude loops.
An emergency stop can also be sent manually:

```bash
ros2 service call /cf3/emergency std_srvs/srv/Empty '{}'
```

## Software checks

```bash
colcon test --packages-select crazyflie_control --event-handlers console_direct+
colcon test-result --test-result-base build/crazyflie_control --verbose
```

Tests cover sign conventions, yaw wrapping, saturation, estimator decoding,
robot selection, and ROS 2 mission/fallback behavior with a mock server. They
do not connect to a radio or fly a drone.
