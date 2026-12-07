# PID controllers and motor commands

This guide explains the velocity controller and body-rate/thrust controller used
by the swarm examples, and how firmware turns their commands into motor PWM.
Body rates `[p, q, r]` are called **attitude rates** in
[Bitcraze's controller overview](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/docs/functional-areas/sensor-to-control/controllers.md).

## From a setpoint to motor PWM

With the firmware PID controller selected (`stabilizer.controller = 1`), each
loop supplies a target to the next loop. The command mode selects where to enter
this chain:

```mermaid
flowchart TD
    position["Position PID"] -->|Desired velocity| velocity["Velocity PID"]
    velocity -->|Desired roll/pitch| attitude["Attitude PID"]
    yaw["Desired yaw"] --> attitude
    attitude -->|Desired attitude rates| rate["Attitude-rate PID"]
    rate -->|Roll/pitch/yaw corrections| mixer["Motor mixer"]
    velocity -->|Collective thrust| mixer
    mixer --> output["Battery compensation and output limits"]
    output --> motors["M1, M2, M3, M4 PWM"]
```

1. **Position → velocity:** compare the position target with estimated position
   to obtain a velocity target.
2. **Velocity → attitude and thrust:** compare desired and estimated velocity.
   Horizontal corrections set roll/pitch; vertical correction adjusts collective
   thrust around the hover value. The firmware rotates horizontal values using yaw.
3. **Attitude → attitude rate:** compare desired roll/pitch/yaw with estimated
   attitude to obtain desired angular rates.
4. **Attitude rate → axis corrections:** compare desired rates with gyroscope
   measurements to obtain roll, pitch and yaw control outputs.
5. **Mixer → motor PWM:** combine those outputs with collective thrust, apply
   battery compensation when enabled and output limits, then write each motor's
   PWM duty cycle through `motorsSetRatio()` (brushed Crazyflie).

| Command sent to the drone | Firmware loops used before mixing |
| --- | --- |
| Position + yaw | Position → velocity → attitude → attitude rate |
| Velocity + yaw rate | Velocity → attitude → attitude rate |
| Attitude + thrust | Attitude → attitude rate |
| Body rate + thrust | Attitude rate for roll/pitch; yaw behavior below |

In the checked firmware (`2026.08`), yaw-rate commands are integrated into a
moving yaw-angle target, so yaw still passes through the attitude loop.
Position/velocity loops run at 100 Hz; attitude/rate loops run at 500 Hz.
These onboard rates are separate from the ROS command publication rate.
See [controller_pid.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/controller/controller_pid.c),
[position_controller_pid.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/controller/position_controller_pid.c)
and [attitude_pid_controller.c](https://github.com/bitcraze/crazyflie-firmware/blob/2026.08/src/modules/src/controller/attitude_pid_controller.c).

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

## Velocity controller (PD)

The computer runs
[VelocityPDController](../crazyflie_control/crazyflie_control/lib/flight_control.py#L139)
to turn position and velocity tracking errors into world velocity commands:

```text
v_cmd = v_ref + Kp * (position_ref - position) + Kd * (v_ref - v)
yaw_rate_cmd = yaw_rate_ref + yaw_Kp * wrap(yaw_ref - yaw)
```

The reference velocity provides feedforward. This implementation uses PD
feedback (`Ki = 0`); the firmware runs the downstream velocity, attitude and
attitude-rate PID loops shown above.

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
