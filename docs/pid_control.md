# Drone dynamics, PID layers, and conventions

[Back to README](../README.md) · [Run the demos](demos.md) ·
[Implement a controller](body_rate_control.md)

## Frames, values, and signs

Use a right-handed world frame named `mocap`, with `+z` upward. Its horizontal
axes are defined by your mocap calibration. The body frame has `+x` forward,
`+y` left, and `+z` up. World and body horizontal axes coincide only at zero yaw.
Positive rotations follow the right-hand rule:

| Quantity | Positive direction / convention |
| --- | --- |
| World `x`, `y`, `z` | Mocap axes; `+z` is upward |
| Body roll `φ`, rate `p` | About forward `+x`; left side rises and right side lowers |
| Standard body pitch `θ`, rate `q` | About left `+y`; nose rotates downward |
| Yaw `ψ`, rate `r` | About upward `+z`; counterclockwise when viewed from above |
| Collective thrust | Along body `+z`; larger command generally increases lift |
| Position error | Desired position minus measured position |
| Velocity error | Desired velocity minus measured velocity |
| Angular error | Desired minus measured, wrapped to the shortest signed angle |

**Firmware pitch has the opposite sign to the standard pitch used by the
offboard controller interface.** The raw `stabilizer.pitch` log and the internal
`CascadedPIDController` use that firmware convention. `BodyRateFlight` and
`PIDController` handle conversion at their boundaries.

| Interface / value | Position and linear velocity | Angles / angular rates |
| --- | --- | --- |
| `/poses` | World position in m | Orientation quaternion, ROS ordering `x,y,z,w` |
| Raw `/cfN/state_estimate` | Position in mm, velocity in mm/s | Roll, firmware pitch, yaw in degrees |
| Decoded `StateEstimate` | m and m/s | Still raw firmware attitude in degrees |
| Custom controller `compute()` | World position in m and velocity in m/s | Standard RPY in degrees; estimated body `[p,q,r]` in deg/s |
| `Reference` | World position m, velocity m/s, acceleration m/s² | `yaw_deg` in degrees |
| `/cfN/cmd_velocity_world` | World velocity in m/s | `yaw_rate` in deg/s in this stack |
| `BodyRateCommand` | `thrust_pwm`: raw collective command | Standard body rate requests in deg/s |
| Dynamics equations below | SI units | Radians and rad/s |

`dt` is always in seconds. Convert degrees to radians before trigonometric
functions or SI dynamics calculations. Raw collective thrust is neither a force
in newtons nor a normalized number between zero and one.

### High-level go-to yaw mismatch in the current source

The position service's XYZ goal is in metres, and `relative=true` adds a
world-frame offset to the current planned position. The yaw path has an existing
unit inconsistency:

- [FlightDemo.go_to()](../crazyflie_control/crazyflie_control/demo_common.py)
  receives radians, then converts to degrees for `GoTo.Request.yaw`.
- [GoTo.srv](../crazyswarm2/crazyflie_interfaces/srv/GoTo.srv) labels `yaw` as
  degrees, and the local C++ server forwards that number unchanged.
- The firmware's high-level `go_to` planner consumes radians. The Python
  `Crazyflie.goTo()` API also documents radians.

Thus the current basic/pattern demos' intended heading hold and final heading
may differ from the actual heading for nonzero yaw. Reconcile this path before
relying on those heading requests in a new experiment. The velocity demo turns
through `cmd_velocity_world`, and body-rate demos use their own rate contract.
The firmware implementation is in
[crtp_commander_high_level.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/crtp_commander_high_level.c)
and [planner.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/planner.c).

## Quadrotor dynamics

Let `x` be world position, `v` world velocity, `R` the rotation from body to world,
`ω = [p,q,r]` body angular velocity, `J` the inertia matrix, and `m` the total
flying mass. With upward unit vector `e₃ = [0,0,1]`, collective thrust `T`, and
body moment `τ`, a rigid-body model is:

```math
\dot{x} = v
```

```math
m\dot{v} = T R e_3 - mg e_3 + f_{\mathrm{dist}}
```

```math
\dot{R} = R\widehat{\omega},\qquad
J\dot{\omega} = \tau - \omega \times (J\omega) + \tau_{\mathrm{dist}}.
```

Here `g ≈ 9.81 m/s²` and `hat(ω)` is the skew-symmetric cross-product matrix.
The disturbance terms collect effects omitted from the basic model, such as
drag and unmodeled forces. Mass includes decks and markers; inertia and thrust
calibration depend on the actual airframe.

Each rotor produces approximately `fᵢ = k_f Ωᵢ²`, so `T = Σfᵢ`. Its arm and
spin direction determine its roll, pitch, and yaw moment contribution. The
firmware motor mixer turns collective thrust and rate-controller corrections
into four motor commands. Use the firmware's motor numbering and spin layout
when implementing a mixer; the ROS demos do not command individual motors.

For a level drone, hover requires approximately `T = mg`. When tilted,
vertical lift becomes `T cos(φ) cos(θ)`, so maintaining altitude generally
requires more thrust. The default offboard PID uses an approximate hover trim
and vertical feedback; it has no explicit tilt compensation or identified
PWM-to-force model.

For small roll/pitch, yaw `ψ`, and thrust near hover:

```math
\begin{bmatrix}a_x\\a_y\end{bmatrix}
\approx g\begin{bmatrix}
\cos\psi & \sin\psi\\
\sin\psi & -\cos\psi
\end{bmatrix}
\begin{bmatrix}\theta\\\phi\end{bmatrix}.
```

At yaw zero, positive standard pitch accelerates toward world `+x`, and negative
roll accelerates toward world `+y`. This explains the horizontal controller's
signs. A quadrotor first tilts its thrust vector to produce horizontal motion.

## The PID cascade

Each outer loop requests the setpoint for the next inner loop:

```mermaid
flowchart LR
    P[Position target, m] --> PP[Position PID]
    PP --> V[Velocity target, m/s]
    V --> VP[Velocity PID]
    VP --> A[Roll and pitch targets, deg]
    VP --> T[Collective thrust]
    Y[Yaw target, deg] --> AP[Attitude PID]
    A --> AP
    AP --> W[Rate targets, deg/s]
    W --> RP[Onboard rate PID]
    G[Gyroscope feedback] --> RP
    RP --> M[Motor mixer]
    T --> M
    M --> D[Drone]
```

Position, velocity, and attitude estimates feed back to their respective PIDs.
The firmware PID position/velocity loops run at `100 Hz`; attitude and rate loops
run at `500 Hz`. The outer Python body-rate controller runs at `50–100 Hz`.
These rates describe the selected PID path; they are separate from the ROS log
rate. See [Bitcraze's controller overview](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/controllers/)
and the versioned [firmware controller source](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/controller/controller_pid.c).

| Layer | Error | Output | Firmware parameter group |
| --- | --- | --- | --- |
| Position | m | Desired velocity, m/s | `posCtlPid` |
| Horizontal velocity | m/s | Desired roll/pitch, degrees | `velCtlPid` |
| Vertical velocity | m/s | Collective thrust adjustment | `velCtlPid` |
| Attitude | degrees | Desired angular rates, deg/s | `pid_attitude` |
| Angular rate | deg/s | Actuator corrections, then motor mixing | `pid_rate` |

### Which loops does each demo use?

| Command / demo | Offboard control | Onboard PID control |
| --- | --- | --- |
| Takeoff/land and position offsets | Mission sequence and trajectory requests | Position, velocity, attitude, rate |
| Velocity demo | Waypoint position PD produces world velocity | Velocity, attitude, rate |
| CBF demo | Goal seeking, planar CBF velocity filter, altitude feedback | Velocity, attitude, rate |
| Body-rate hover/circle | Position, velocity, attitude, collective thrust | Roll/pitch rate; yaw attitude and rate |

**Yaw exception:** in firmware `2026.08`, rate-mode yaw is integrated into a
yaw-angle target and still passes through the onboard yaw-attitude PID.
Roll and pitch rate setpoints directly replace their attitude-loop outputs.
The advanced interface therefore provides direct roll/pitch rates, a yaw-rate
request, and raw collective thrust. A controller requiring three fully direct
body-rate axes needs a corresponding firmware change.

## Offboard PID implementation and gains

The default [PIDController](../crazyflie_control/crazyflie_control/body_rate_control.py)
wraps [CascadedPIDController](../crazyflie_control/crazyflie_control/cascaded_pid.py).
Its discrete PID uses:

```math
e_k = r_k-y_k,\qquad
I_k = \operatorname{clip}(I_{k-1}+e_k\Delta t,-I_{\max},I_{\max})
```

```math
u_k = \operatorname{clip}\left(K_p e_k + K_i I_k +
K_d\frac{e_k-e_{k-1}}{\Delta t},u_{\min},u_{\max}\right).
```

It suppresses the derivative on the first update, wraps angular differences,
and conditionally accepts integral updates to reduce windup at saturation.
It differentiates error after initialization, so later reference jumps can
still produce derivative kicks. Smooth references help avoid these jumps.

The offboard gains are defined by `default_pid_parameters()`; they are
**not read from the drone's PID parameters**. Only `posCtlPid.thrustBase` and
`posCtlPid.thrustMin` are queried during preflight.

| Offboard loop | Axis | Kp | Ki | Kd | Integral bound |
| --- | --- | --- | --- | --- | --- |
| Position | x, y | 2.0 | 0.0 | 0.0 | ±1 |
| Position | z | 2.0 | 0.5 | 0.0 | ±1 |
| Velocity | x, y | 25.0 | 1.0 | 0.0 | ±1 |
| Velocity | z | 25.0 | 15.0 | 0.0 | ±1 |
| Attitude | roll, pitch | 6.0 | 3.0 | 0.0 | ±20 |
| Attitude | yaw | 6.0 | 1.0 | 0.35 | ±20 |

Integral bounds apply to the integrated error, before multiplying by `Ki`.
Gains depend on the input/output units: changing attitude inputs from degrees
to radians without adjusting gains changes controller behavior.

| Offboard PID output | Bound / calculation |
| --- | --- |
| Desired horizontal velocity | Each axis within ±1.0 m/s |
| Desired vertical velocity | ±0.5 m/s |
| Desired roll/pitch | Each within ±20° |
| Rate requests | Each within ±180 deg/s |
| Collective thrust | `thrustBase + 1000 × vertical_velocity_PID_output` |
| Active PID thrust range | `thrustMin` through `60000` |
| Command transport range | `0` through `60000`; zero is used for unlocking/stopping |

The local CF2 firmware defaults are `thrustBase = 36000` and
`thrustMin = 20000`; build options or live parameter settings may change them.
For reference, that firmware's default **onboard rate** gains `(Kp, Ki, Kd)`
are roll/pitch `(250, 500, 2.5)` and yaw `(120, 16.7, 0)`.
These values remain onboard and are not part of the Python cascade.
See [CF2 platform defaults](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/platform/interface/platform_defaults_cf2.h).

You can inspect live firmware parameters exposed by the server, for example:

```bash
ros2 param get /crazyflie_server cf3.params.posCtlPid.thrustBase
ros2 param get /crazyflie_server cf3.params.pid_rate.roll_kp
```

The Python controller is a hover-oriented adaptation: it closes its horizontal
PIDs in world coordinates and rotates their outputs using measured yaw. Firmware
closes its horizontal loops in yaw-aligned coordinates and uses different PID
filtering/reset behavior. Matching gain numbers does not make the two controllers
equivalent. The default Python PID uses `Reference.position` and `yaw_deg`;
reference velocity/acceleration and estimated angular velocity are available for
replacement controllers.

## Body-rate transport signs

For desired standard body rate requests `[p,q,r]`, the C++ path publishes
`geometry_msgs/msg/Twist` on `/cfN/cmd_vel_legacy` as:

| Twist field | Value | Unit |
| --- | --- | --- |
| `linear.x` | `q` | deg/s |
| `linear.y` | `p` | deg/s |
| `linear.z` | Collective thrust | Raw PWM command |
| `angular.z` | `-r` | deg/s |

`angular.x` and `angular.y` are unused. This is a legacy command encoding;
the `linear` fields do not represent linear velocities.

The C++ server sends packet roll `linear.y`, pitch `-linear.x`, and yaw
`angular.z`. Packet pitch therefore has the inverted firmware convention.
The firmware RPYT decoder negates packet yaw, so the published `-r` becomes
the desired positive yaw-rate request. With roll/pitch/yaw stabilization modes
set to `0`, the packet fields are interpreted as rate requests. Otherwise the
same fields can have different meanings. The cflib legacy path adds its own
pitch conversion; the body-rate flight wrapper rejects that backend.

For example, at yaw zero:

| Desired behavior | Standard command | Legacy C++ field |
| --- | --- | --- |
| Accelerate toward `+x` | Positive pitch target, then positive `q` while tilting | Positive `linear.x` |
| Accelerate toward `+y` | Negative roll target, then negative `p` while tilting | Negative `linear.y` |
| Turn counterclockwise from above | Positive `r` | Negative `angular.z` |

Let [BodyRateFlight](../crazyflie_control/crazyflie_control/body_rate_flight.py)
apply these conversions when implementing a new controller. Return standard
rates once, without another manual pitch or yaw inversion. Euler angle rates
and body angular rates differ away from level attitude; the default controller
is intended for small tilts. The wrapper estimates body rates from attitude
samples with an Euler-to-body transformation, rather than receiving raw gyro
telemetry.
