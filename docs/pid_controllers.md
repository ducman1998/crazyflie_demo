# Firmware PID cascade and motor PWM

This guide explains the **onboard cascaded PID** in Crazyflie firmware and how
its setpoints and controller outputs become per-motor PWM commands. It also
distinguishes that firmware controller from the velocity and body-rate PID
controllers used by the swarm demos. This guide calls angular velocity
components `[p, q, r]` **body rates**. Some firmware APIs and documentation use
the potentially confusing name “attitude rate” for these body-rate setpoints
and measurements.

## Onboard cascaded PID: setpoint to motor PWM

With the firmware PID controller selected (`stabilizer.controller = 1`), the
stabilizer runs the state estimator and controller before power distribution.
The setpoint mode determines which outer loops are used; each active loop
supplies a target to the next loop:

```mermaid
flowchart TD
    command["Selected setpoint mode"] -->|Position target| position["Position PID"]
    position -->|Desired velocity| velocity["Velocity PID"]
    command -->|Velocity target| velocity
    velocity -->|Desired roll/pitch| attitude["Attitude PID"]
    command -->|Attitude target| attitude
    yaw["Desired yaw"] --> attitude
    attitude -->|Desired body rates| rate["Body-rate PID"]
    command -->|Body-rate target| rate
    rate -->|Roll/pitch/yaw corrections| mixer["Motor mixer"]
    velocity -->|Collective thrust| mixer
    command -->|Thrust target| mixer
    mixer --> output["Battery compensation and output limits"]
    output --> motors["M1, M2, M3, M4 PWM"]
```

1. **Position → velocity:** for an axis in absolute-position mode, compare
   desired and estimated position to produce a velocity target. An axis already
   in velocity mode supplies its velocity target directly.
2. **Velocity → attitude and collective thrust:** compare the velocity target
   with estimated velocity. Horizontal velocity PID outputs become desired
   roll/pitch angles (with frame conversion using estimated yaw); vertical
   velocity PID output adjusts collective thrust around the configured hover
   thrust. If a command enters at a later stage, the preceding position or
   velocity loops are skipped.
3. **Attitude → body-rate target:** compare desired and estimated roll, pitch
   and yaw to produce body-rate targets. Attitude setpoints use this loop;
   roll/pitch body-rate setpoints bypass it. Firmware integrates a yaw-rate
   setpoint into a yaw-angle target, so yaw still passes through the attitude
   loop.
4. **Body-rate → axis corrections:** compare desired body rates with gyroscope
   measurements. The body-rate PIDs produce roll, pitch and yaw corrections. A
   body-rate command therefore bypasses the position, velocity and (for
   roll/pitch) attitude loops, but still uses the body-rate PIDs.
5. **Power distribution → motor requests:** the mixer combines collective thrust
   with the three corrections to make four per-motor requests. The legacy
   controller uses the X-mixer formula below; other controller modes can
   allocate force/torque or accept normalized per-motor forces.
6. **Compensation and output:** firmware applies battery compensation, reduces
   all motor requests together if the maximum exceeds the output range, and
   enforces the configured minimum thrust. The resulting 16-bit ratios go to
   `motorsSetRatio()`, where the selected motor driver maps them to its PWM or
   ESC protocol output.

| Command sent to the drone | Firmware loops used before mixing |
| --- | --- |
| Position + yaw | Position → velocity → attitude → body rate |
| Velocity + yaw rate | Velocity → attitude → body rate |
| Attitude + thrust | Attitude → body rate |
| Body rate + thrust | Body-rate PID for roll/pitch; yaw rate integrates to a yaw target, then uses attitude and body-rate PID |

In the checked firmware (`2026.08`), position/velocity loops run at 100 Hz;
attitude and body-rate loops run at 500 Hz.
These onboard rates are separate from the ROS command publication rate.
See [controller_pid.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/controller/controller_pid.c),
[position_controller_pid.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/controller/position_controller_pid.c)
and [attitude_pid_controller.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/controller/attitude_pid_controller.c).
The stabilizer's motor-output path is in
[stabilizer.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/stabilizer.c),
the allocator in
[power_distribution_quadrotor.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/power_distribution_quadrotor.c),
and the hardware mapping in
[motors.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/drivers/src/motors.c).

**Convert total thrust in newtons to firmware collective thrust (`collective_thrust`):**

Using a linear scaling with a maximum thrust of **0.1125 N per motor**:

```text
T = thrustN * 65535 / (4 * 0.1125)
```

Here, `thrustN` is collective thrust in the usual drone dynamics sense: the
**sum of the thrusts of all four rotors**, in newtons. `T` is the
firmware common thrust command on the 0–65535 scale. The denominator
`4 * 0.1125 = 0.45 N` is the total maximum thrust assumed for the four motors.

The legacy X mixer is implemented by `powerDistributionLegacy()` in
[power_distribution_quadrotor.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/power_distribution_quadrotor.c).
Using its firmware signs, we have:

```math
\begin{bmatrix}
M_1 \\
M_2 \\
M_3 \\
M_4
\end{bmatrix}
=
\begin{bmatrix}
1 & -1 &  1 &  1 \\
1 & -1 & -1 & -1 \\
1 &  1 & -1 &  1 \\
1 &  1 &  1 & -1
\end{bmatrix}
\begin{bmatrix}
T \\[6pt]
\dfrac{\tau_x}{2} \\[6pt]
\dfrac{\tau_y}{2} \\[6pt]
\tau_z
\end{bmatrix}
```

Equivalently, expanding each row:

```math
\begin{aligned}
M_1 &= T - \frac{\tau_x}{2} + \frac{\tau_y}{2} + \tau_z \\[6pt]
M_2 &= T - \frac{\tau_x}{2} - \frac{\tau_y}{2} - \tau_z \\[6pt]
M_3 &= T + \frac{\tau_x}{2} - \frac{\tau_y}{2} + \tau_z \\[6pt]
M_4 &= T + \frac{\tau_x}{2} + \frac{\tau_y}{2} - \tau_z
\end{aligned}
```

Here, $\tau_x$, $\tau_y$, and $\tau_z$ denote the roll, pitch, and yaw torque control
outputs in firmware command units. The torque and collective-thrust scale
factors from the physical allocation model are absorbed into the firmware PID
gains, so the mixer operates on already-scaled outputs rather than thrust in
newtons and torque in newton-metres. The factors $\frac{1}{4}$,
$\frac{1}{4l}$, and $\frac{1}{4k}$
from the physical model are therefore not applied again here; the explicit
roll/pitch division by two above follows the legacy firmware mixer.

These are motor requests before compensation and limiting. The
[mixer](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/power_distribution_quadrotor.c)
combines thrust and rotation corrections; the
[stabilizer](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/stabilizer.c) applies
compensation and limits, and the
[motor driver](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/drivers/src/motors.c) converts each
16-bit request to the hardware PWM resolution. One collective thrust command
therefore produces four independently adjusted motor outputs.

## Velocity PID used by the velocity swarm demo

The computer runs
[VelocityPDController](../crazyflie_control/crazyflie_control/lib/flight_control.py#L139)
to turn position and velocity tracking errors into world velocity commands:

$$
\begin{aligned}
\mathbf{v}_{\mathrm{cmd}}
  &= \mathbf{v}_{\mathrm{ref}}
   + K_p \left(\mathbf{p}_{\mathrm{ref}} - \mathbf{p}\right)
   + K_d \left(\mathbf{v}_{\mathrm{ref}} - \mathbf{v}\right), \\
\dot{\psi}_{\mathrm{cmd}}
  &= \dot{\psi}_{\mathrm{ref}}
   + K_{p,\psi}\,\operatorname{wrap}\left(\psi_{\mathrm{ref}} - \psi\right).
\end{aligned}
$$

The reference velocity provides feedforward. This host-side implementation uses
PD feedback (`Ki = 0`) to generate velocity and yaw-rate setpoints. It is not
the onboard position/velocity PID: the firmware takes these velocity targets
and runs its velocity, attitude and body-rate loops shown above.

| Axis | Kp | Ki | Kd |
| --- | --- | --- | --- |
| World X, Y | 2.0 | 0.0 | 0.25 |
| World Z | 3.0 | 0.0 | 0.25 |
| Yaw | 2.5 | 0.0 | 0.0 |

These gains are constant constructor defaults. Positions use metres, velocities
use m/s, and yaw uses radians. The shared flight loop limits velocity and yaw-rate
commands before publishing `/cfN/cmd_velocity_world`. See the
[velocity launch guide](swarm_velocity_control.md) to run it.

## Body-rate and thrust controller (cascaded PID)

The computer runs the **position → velocity → attitude** stages and sends
`BodyRateCommand(angular_velocity=[p, q, r], thrust_pwm=collective)`.
The firmware handles the remaining rate control and motor output stages above.
The Python cascade is implemented in
[cascaded_pid.py](../crazyflie_control/crazyflie_control/lib/cascaded_pid.py).

Horizontal velocity corrections are rotated using measured yaw to form
roll/pitch targets. The vertical velocity loop produces
`thrustBase + 1000 × vertical_velocity_PID_output`, bounded between `thrustMin`
and `60000`. The default cascade uses target position and yaw; target velocity
and acceleration are available to custom controllers.

### Constant gains

The gains below are fixed in
[default_pid_parameters()](../crazyflie_control/crazyflie_control/lib/body_rate_control.py#L28).
They stay constant across drones and flight phases, with no online adaptation.
Each drone keeps its own PID history, including when a controller is shared.

| Loop | Axes | Kp | Ki | Kd |
| --- | --- | --- | --- | --- |
| Position | X, Y | 2.0 | 0.0 | 0.0 |
| Position | Z | 2.0 | 0.5 | 0.0 |
| Velocity | X, Y | 25.0 | 1.0 | 0.0 |
| Velocity | Z | 25.0 | 15.0 | 0.0 |
| Attitude | Roll, pitch | 6.0 | 3.0 | 0.0 |
| Attitude | Yaw | 6.0 | 1.0 | 0.35 |

Edit `default_pid_parameters()` to tune the Python cascade. Preflight reads each
drone's `posCtlPid.thrustBase` and `posCtlPid.thrustMin` for thrust calibration.
Firmware gains are configured separately through `posCtlPid`, `velCtlPid`,
`pid_attitude` and `pid_rate` parameters.

### Units and limits

The Python cascade internally uses metres, seconds and degrees. The
[BodyRatePIDController adapter](../crazyflie_control/crazyflie_control/lib/flight_control.py)
returns body rates in rad/s; the adapters handle angular units and wire signs.
Collective thrust uses raw firmware units, with the per-motor PWM calculated
onboard as shown above.

Default limits are ±1 m/s per horizontal velocity axis, ±0.5 m/s vertically,
±20° roll/pitch targets and ±180°/s per rate command. Integral bounds and
conditional integration reduce windup when outputs saturate.

See the [body-rate launch guide](swarm_body_rate_thrust_control.md) to run it.
