# Swarm Body-Rate and Thrust Control

By the end of this guide, you will be able to fly a swarm of Crazyflies using
body-rate and thrust commands. The code uses shared libraries that you can
extend with your own controllers (e.g. learned controllers): override
`trajectory(t, states)` to return a target for each drone at time `t`, and
`create_tracking_controller(drone)` to initialize your controller. You can decide
whether to share one controller instance across the swarm or use a separate
instance per drone.

The base code already checks drone status, telemetry freshness and flight bounds.
If a check fails (e.g. arming times out or a drone drifts too far during takeoff),
it stops the mission and attempts landing/disarming recovery for active drones.
Bounds checks cover altitude throughout the flight and horizontal drift during
takeoff.

Choose the mocap forwarding, state logging and control rates carefully in your
launch commands to avoid overloading the Crazyradio links.

## !!! IMPORTANT:

- Before another run, return the drones to their configured starting positions
  and restart the server to repeat marker association and estimator reset.
- A single marker provides position only; yaw is estimated onboard and may drift.
- Body-rate control requires the C++ server backend.
- If the same code behaves differently on subsequent runs, try unplugging and reconnecting all Crazyradio PA dongles, as they sometimes behave unexpectedly after prolonged use.

## 1. Requirements

- Crazyflie drones with one marker each.
- Crazyradio PA radios matching the configured radio URIs.
- An OptiTrack system streaming raw unlabeled markers over NatNet.
- A computer with ROS 2 and this workspace built.

## 2. Communication

<p align="center">
  <img src="./images/CF advanced comm diagram - Velocity control.png" width="800" />
</p>

The communication path is the same as in the velocity guide. The tracking node
associates markers with drone names, and the C++ server forwards positions and
commands through each drone's configured radio, channel, and data rate.

**Note:**

- Body-rate commands use `/cfN/cmd_vel_legacy`: body roll, pitch and yaw rates
  plus collective thrust. The computer runs the tracking controller; the drone
  runs the inner rate controller.
- Estimated position, attitude and velocity arrive on `/cfN/state_estimate`
  and provide controller feedback.

## 3. Setup

In [crazyflie_single_marker.yaml](../crazyflie_control/config/crazyflie_single_marker.yaml),
set radio URIs, **enable only the drones you intend to fly**, and set each
`initial_position` to its measured starting position in mocap coordinates (metres).
Place each drone near that position so the tracker can identify its marker.
Keep the supervisor log enabled and **enable state-estimate publishing**:

```yaml
state_estimate:
    frequency: 50  # Hz; an explicit state_log_rate_hz overrides this
    # Position (mm), compressed quaternion, velocity (mm/s), gyro (mrad/s).
    vars: [stateEstimateZ.x, stateEstimateZ.y, stateEstimateZ.z,
            stateEstimateZ.quat, stateEstimateZ.vx, stateEstimateZ.vy, stateEstimateZ.vz,
            stateEstimateZ.rateRoll, stateEstimateZ.ratePitch, stateEstimateZ.rateYaw]
```

In [motion_capture_single_marker.yaml](../crazyflie_control/config/motion_capture_single_marker.yaml),
set the mocap host address. In Motive, enable NatNet multicast streaming,
Unlabeled Markers, Rigid Bodies, and Z-up axes. Disable the drones' rigid-body
assets so their markers are streamed as unlabeled points (**already configured**).

Run commands from `ros2_ws` and source the workspace in each terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

The commands below use the installed configuration. After editing source YAML
files, rebuild `crazyflie_control` and source the workspace again.

## 4. Run

**Start the server in terminal 1:**

```bash
ros2 launch crazyflie_control server_single_marker.launch.py \
  query_all_values_on_connect:=true \
  mocap_forward_rate_hz:=20 state_log_rate_hz:=20
```

`query_all_values_on_connect:=true` loads the firmware values needed to read
thrust calibration and save controller modes before flight.

Wait for tracking and server initialization. `mocap_forward_rate_hz` caps
position forwarding to the radios; `0` forwards every mocap frame.
`state_log_rate_hz` sets publication of `/cfN/state_estimate` (20 Hz here).
These rates are independent: higher rates increase radio traffic, so check
state rates and gaps before flying.

**Optional connection check in terminal 2:**

```bash
ros2 launch crazyflie_control connection_benchmark.launch.py \
  state_log_rate_hz:=20
```

Check that every enabled drone publishes fresh state near the expected 50 Hz,
without stale or missing data. Match `state_log_rate_hz` to terminal 1. The
benchmark sends zero-velocity traffic by default. **Stop this launch
with Ctrl-C and wait for it to exit before starting terminal 3.**

**Start the flight in terminal 3 (keep terminal 1 running):**

```bash
ros2 launch crazyflie_control swarm_body_rate_thrust_control.launch.py control_rate_hz:=20
```

The mission automatically arms after readiness checks; there is no keyboard
confirmation. Important arguments for this launch:

| Argument | Default / purpose |
| --- | --- |
| `square_size`, `tracking_duration` | 1 m sides; 10 s for the whole square, excluding takeoff/landing |
| `takeoff_height` | 0.5 m above each drone's measured ground |
| `takeoff_duration`, `land_duration` | 3 s ascent/descent references; landing waits for touchdown |
| `control_rate_hz` | 50 Hz; supported range 20–100 Hz |
| `state_timeout` | 0.35 s maximum accepted state age |
| `max_body_rate`, `max_thrust_pwm` | Body-rate limit per axis: π rad/s; maximum raw thrust: 60000 |
| `horizontal_radius` | 0.3 m maximum XY drift during takeoff |
| `crazyflies_yaml_file`, `frame_id` | Same inventory as server; estimator frame defaults to `mocap` |
| `share_tracking_controller` | `true`: one controller shared across drones; `false`: one per drone |
| `command_mode` | `body_rate`; uses [cascaded PID](../crazyflie_control/crazyflie_control/lib/cascaded_pid.py) by default |
| `rviz` | `true`; set `false` to disable RViz and the position/ID/trail renderer |

Use `name:=value` overrides or `--show-args` to list all launch arguments.

## 5. Flight Sequence

1. Select the enabled inventory, check state/supervisor feedback, read thrust
   calibration, and save/apply the firmware modes needed for body-rate control.
2. Arm and climb above each drone's measured ground.
3. Fly one square along world +X, +Y, -X, -Y, anchored to each drone's measured
   position and yaw at tracking entry, holding height and yaw.
4. Land, confirm motor stop, disarm and restore saved firmware settings.

Takeoff and normal landing use an independent default
[cascaded PID](../crazyflie_control/crazyflie_control/lib/cascaded_pid.py) per drone. On failure or Ctrl-C, the mission attempts onboard landing
recovery; keep the server running until cleanup finishes.

## 6. Code and custom controllers

- [swarm_body_rate_thrust_control.launch.py](../crazyflie_control/launch/swarm_body_rate_thrust_control.launch.py):
  launch defaults and mission options.
- [swarm_body_rate_thrust_control.py](../crazyflie_control/crazyflie_control/swarm_body_rate_thrust_control.py):
  main mission logic; edit `trajectory(t, states)` to supply a `TargetState` per
  drone, or `create_tracking_controller(drone)` to return your own controller.
- [swarm_flight.py](../crazyflie_control/crazyflie_control/lib/swarm_flight.py):
  shared readiness, arming, takeoff, landing and recovery logic.

Implement the `Controller` interface in
[flight_control.py](../crazyflie_control/crazyflie_control/lib/flight_control.py):
set `command_mode = 'body_rate'` and implement `compute(state, target, dt)` to
return `BodyRateCommand(angular_velocity=[p, q, r], thrust_pwm=collective)`.
Rates use body axes (x forward, y left, z up) in rad/s; thrust uses raw firmware
PWM. [drone_interface.py](../crazyflie_control/crazyflie_control/lib/drone_interface.py)
handles wire units and signs. Default PID gains are in
[body_rate_control.py](../crazyflie_control/crazyflie_control/lib/body_rate_control.py).

Use `reset()` for controller history. With `share_tracking_controller:=true`,
keep per-drone history keyed by `state.drone_name`. The base handles command
publishing and takeoff/landing, so these hooks are enough to replace tracking.
See [Firmware PID cascade and motor PWM](pid_controllers.md) for the default controller.
