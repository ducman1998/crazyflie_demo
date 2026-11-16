# Body-rate and thrust control; adding a controller

[Back to README](../README.md) · [Dynamics and conventions](pid_control.md) ·
[Configuration](configuration.md)

## Run the supplied missions

These missions require the bundled **C++ server**, the combined state log, fresh
named mocap poses, and `supervisor.info` feedback. The flight node checks the
server's `control_backend` parameter before configuring or arming the drone.

The commands below explicitly set both rates to `50 Hz`. On the server,
`state_log_rate_hz` sets the state-estimate telemetry frequency. On the
controller, `control_rate_hz` sets the offboard control/command frequency.
Adjust these arguments to change the rates for your experiment.

With ROS and the built workspace sourced, start terminal 1:

```bash
# Terminal 1: server state logging at 50 Hz.
ros2 launch crazyflie_control server.launch.py \
  crazyflie_id:=cf3 state_log_rate_hz:=50
```

In terminal 2, run the hover mission:

```bash
# Terminal 2: controller at 50 Hz.
ros2 launch crazyflie_control body_rate_hover_simple.launch.py \
  crazyflie_id:=cf3 takeoff_height:=0.5 hover_duration:=3.0 control_rate_hz:=50.0
```

It uses PID to rise `0.5 m` above startup ground, holds measured XY/yaw at the
requested altitude, then uses PID to descend. Default takeoff/landing durations
are each `4 s`. The launch defaults to a `1 m` takeoff and `3 s` hover.

After it exits, run a circle:

```bash
# Terminal 2: controller at 50 Hz, using the same running server.
ros2 launch crazyflie_control body_rate_circle_demo.launch.py \
  crazyflie_id:=cf3 takeoff_height:=0.5 circle_radius:=0.2 \
  tracking_duration:=10.0 control_rate_hz:=50.0
```

The circle starts and ends at the measured tracking start, with quintic timing
that makes reference speed and acceleration zero at both endpoints. Its plane
is world XY, and altitude/yaw stay at the measured tracking-start values. The
circle center is one radius in world `-x` from its start: the farthest point is
**two radii from the start**. Its horizontal guard radius, measured from the
takeoff anchor, is `2 × circle_radius + 0.75 m`. The hover guard radius is `0.75 m`.

The circle **launch** defaults to radius `1.0 m` and duration `10 s`; the command
above explicitly selects a smaller radius. Increase duration with radius to
avoid increasing reference speed, for example `circle_radius:=1.0
tracking_duration:=20.0`.

The controller rate defaults to `50 Hz` and accepts `50–100 Hz`. For matching
server/controller rates, choose `50` or `100 Hz`; the server accepts only the
discrete log rates listed in the [configuration guide](configuration.md#state-estimates-and-logging).
To run at `100 Hz`, change both the server log rate and the mission rate:

```bash
# Terminal 1: restart the server with state logging at 100 Hz.
ros2 launch crazyflie_control server.launch.py \
  crazyflie_id:=cf3 state_log_rate_hz:=100
```

```bash
# Terminal 2: controller at 100 Hz.
ros2 launch crazyflie_control body_rate_hover_simple.launch.py \
  crazyflie_id:=cf3 takeoff_height:=0.5 control_rate_hz:=100.0
```

## Firmware mode and command contract

Before nonzero thrust, [BodyRateFlight](../crazyflie_control/crazyflie_control/body_rate_flight.py)
reads thrust calibration, checks telemetry, saves the original mode parameters,
and applies:

| Firmware parameter | Value |
| --- | --- |
| `commander.enHighLevel` | `1` |
| `stabilizer.controller` | `1` (PID) |
| `flightmode.althold` | `0` |
| `flightmode.poshold` | `0` |
| `flightmode.posSet` | `0` |
| `flightmode.stabModeRoll` | `0` (rate) |
| `flightmode.stabModePitch` | `0` (rate) |
| `flightmode.stabModeYaw` | `0` (rate request; firmware yaw-angle loop remains) |

It checks parameter-service acceptance, requests arming, sends a zero-thrust
unlock stream, and requires fresh armed/can-fly supervisor feedback. Service
acceptance confirms parameter forwarding; it is not a firmware readback of
execution. The original parameters are restored after confirmed touchdown and
disarming.

A controller returns:

```python
BodyRateCommand(
    roll_rate_deg_s=p,
    pitch_rate_deg_s=q,
    yaw_rate_deg_s=r,
    thrust_pwm=collective,
)
```

Rates use standard right-handed body axes: x forward, y left, z up. The wrapper
encodes them on `/cfN/cmd_vel_legacy` as `linear.x=q`, `linear.y=p`,
`linear.z=collective`, `angular.z=-r`. Return these standard rates; the wrapper
handles firmware pitch and wire yaw signs. See the
[full sign derivation](pid_control.md#body-rate-transport-signs).

Every output must be finite, each rate must be within `±180 deg/s`, and thrust
within `0–60000`. Invalid outputs raise an error and trigger recovery; the
wrapper does not silently clip a custom controller's output. Thrust is a raw
collective command. Convert any force-based or normalized output using your
airframe's calibration before returning it.

Firmware `2026.08` directly uses roll/pitch rate requests but integrates the
yaw-rate request into a yaw-angle target before the onboard yaw-attitude PID.
Account for that extra yaw loop in a custom control law. Full direct control
of all three body-rate axes requires firmware work.

## Reuse the flight lifecycle

The [BodyRateFlight](../crazyflie_control/crazyflie_control/body_rate_flight.py)
base class owns state reception, control timing, guards, command publication,
arming, recovery, and PID takeoff/landing. Its mission is:

```python
with self._flight():
    self.takeoff()
    self.follow_trajectory(self.trajectory, self.tracking_duration)
    self.land()
```

Use two hooks to extend it:

| Hook | Responsibility |
| --- | --- |
| `trajectory(self, t) -> Reference` | Generate a reference at elapsed tracking time `t`, in seconds |
| `create_tracking_controller(self)` | Construct an object with `compute()` after thrust calibration is available, before arming |

`self.tracking_start_position` and `self.tracking_start_yaw_deg` are captured
after takeoff, immediately before trajectory tracking. Use them inside
`trajectory()`; they are not yet available when the controller factory runs.
Load a learned model or initialize controller weights in the factory so that
loading does not block the active flight loop. The inherited `move()` forwards
the measured state, reference, and actual `dt` to `compute()`.

Takeoff and landing use the base class's own PID. The default tracking PID
copies PID history at phase transitions when its parameters match, preserving
accumulated thrust trim while keeping independent controller objects. A custom
controller must manage its own state and transition behavior; it receives no
automatic PID-state transfer.

## Controller inputs

Implement this method:

```python
def compute(self, current_position, current_orientation,
            current_linear_velocity, current_angular_velocity, reference, dt):
    # Return a BodyRateCommand.
    ...
```

| Input | Shape / meaning |
| --- | --- |
| `current_position` | Three-element array, world XYZ, metres |
| `current_orientation` | Three-element array, standard roll/pitch/yaw, degrees |
| `current_linear_velocity` | Three-element array, world XYZ, m/s |
| `current_angular_velocity` | Three-element array, estimated standard body `[p,q,r]`, deg/s |
| `reference.position` | Three-element array, desired world XYZ, metres |
| `reference.velocity` | Three-element array, desired world velocity, m/s |
| `reference.acceleration` | Three-element array, desired world acceleration, m/s² |
| `reference.yaw_deg` | Desired yaw, degrees |
| `dt` | Actual interval for this control step, seconds |

`Reference` requires finite, three-element vectors. Velocity and acceleration
default to zero. The default PID uses position and yaw; a replacement can use
all fields. Angular velocity is estimated from successive attitude samples
and transformed from Euler derivatives to body rates. It is not gyro telemetry,
and may remain unchanged on a controller tick with no new state sample.

## Complete extension example

The existing [CircleDemo](../crazyflie_control/crazyflie_control/body_rate_circle_demo.py)
already demonstrates both hooks. To add a new controller experiment, create
`crazyflie_control/crazyflie_control/new_controller_demo.py` with the following.
This runnable scaffold delegates to the existing PID; replace the return in
`TrackingController.compute()` with your control law when ready.

```python
from .body_rate_control import PIDController
from .body_rate_flight import BodyRateFlight, run_flight


class TrackingController:
    def __init__(self, thrust_base, thrust_min):
        self.baseline = PIDController(thrust_base, thrust_min)

    def compute(self, current_position, current_orientation,
                current_linear_velocity, current_angular_velocity, reference, dt):
        # Your controller may use every state/reference field listed above.
        # Keep output in BodyRateCommand units and within the wrapper's bounds.
        return self.baseline.compute(
            current_position, current_orientation, current_linear_velocity,
            current_angular_velocity, reference, dt)


class NewControllerDemo(BodyRateFlight):
    def __init__(self):
        super().__init__(node_name='new_controller_demo')

    def create_tracking_controller(self):
        return TrackingController(self.thrust_base, self.thrust_min)

    # The inherited trajectory holds XY/yaw and the requested takeoff altitude.
    # Override trajectory(self, t) to return your own Reference.


def main(args=None):
    run_flight(NewControllerDemo, args)
```

This wrapper is a custom controller type, so its baseline PID starts tracking
without the default type's phase-state transfer. For an unchanged PID baseline
with that transfer, have the factory return `PIDController(...)` directly, as
`CircleDemo` does. Implement an appropriate trim/state transition for your own
controller before flight.

Add its entry to `console_scripts` in
[setup.py](../crazyflie_control/setup.py):

```python
'new_controller_demo = crazyflie_control.new_controller_demo:main',
```

Rebuild from the workspace root and source the overlay:

```bash
colcon build --packages-select crazyflie_control
source install/setup.bash
```

Use the C++ server in terminal 1 with an explicit log rate, then run your
controller in terminal 2 with its explicit control rate:

```bash
# Terminal 1: server state logging at 50 Hz.
ros2 launch crazyflie_control server.launch.py \
  crazyflie_id:=cf3 state_log_rate_hz:=50
```

```bash
# Terminal 2: controller at 50 Hz; source the overlay in this terminal too.
source install/setup.bash
ros2 run crazyflie_control new_controller_demo --ros-args \
  -p crazyflie_id:=cf3 -p takeoff_height:=0.5 -p tracking_duration:=3.0 \
  -p control_rate_hz:=50.0
```

To add another trajectory, return a `Reference` from `trajectory(t)`, or reuse
the ROS-independent `line_reference()` and `circle_reference()` in
[body_rate_trajectories.py](../crazyflie_control/crazyflie_control/body_rate_trajectories.py).
Check reference position, velocity, acceleration, and output bounds offline
before flight. Adding a launch file is optional; expose the chosen mission
parameters using the existing hover/circle launches as examples.

## Flight checks and recovery

Preflight requires at least `1 s` of stable, fresh state/mocap and healthy
supervisor feedback. The current guards include:

| Check | Current threshold |
| --- | --- |
| State / mocap freshness | 0.20 s / 0.15 s |
| Roll/pitch magnitude | 30° |
| Estimated speed | 0.5 m/s in preflight; 2.0 m/s in flight |
| Onboard-to-mocap position disagreement | 0.5 m |
| Control-loop stall | 0.15 s |
| Horizontal radius | 0.75 m for hover; `2r + 0.75 m` for the circle |
| Altitude envelope | Startup ground −0.05 m through ground + takeoff height +0.5 m |

Both measured state and trajectory positions must remain inside the position
envelope. Reference derivatives and model execution time also need to suit the
actual airframe and control frequency; these position guards do not establish
tracking stability.

On a failure or Ctrl-C, the node stops streaming, releases setpoint priority,
and requests onboard landing to ground + `0.04 m`. It sends zero thrust only
after fresh position/velocity confirm touchdown. Cleanup sends zero thrust for
at least `2.2 s` and waits for the supervisor flying flag to clear, then disarms
and restores modes. If touchdown remains unconfirmed, the onboard landing
request remains active and there is no timed motor cut or mode restoration.
A rejected/unavailable fallback service causes a per-drone emergency request.
Recovery depends on the server and radio remaining available.

The package's software tests exercise sign conversions, saturation, telemetry,
trajectory generation, and mission behavior using a mock server. They do not
validate a new controller's hardware stability or send flight commands.
