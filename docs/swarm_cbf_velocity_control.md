# Swarm CBF Velocity Control

By the end of this guide, you will be able to fly a swarm of Crazyflies toward
individual goals using velocity control with a control barrier function (CBF)
acting as a safety filter (other drones and obstacles will be considered as obtacles). You can extend the shared libraries with
your own controllers (e.g. learned controllers): override `trajectory(t, states)`
to return targets and `create_tracking_controller(drone)` to initialize your
controller. You can decide whether to share one tracking controller across the
swarm or use a separate instance per drone; the CBF filter is always shared.

The base checks drone status, telemetry freshness and flight bounds, and attempts
landing/disarming recovery when a check fails. Bounds cover altitude throughout
the flight and horizontal drift during takeoff.

Choose the mocap forwarding, state logging and control rates carefully in your
launch commands to avoid overloading the Crazyradio links.

## !!! IMPORTANT:

- Before another run, return the drones to their configured starting positions
  and restart the server to repeat marker association and estimator reset.
- A single marker provides position only, so drone's yaw may drift when hovering but can be corrected by onboard state estimator during horizontal acceleration.
- If the same code behaves differently on subsequent runs, try unplugging and reconnecting all Crazyradio PA dongles, as they sometimes behave unexpectedly after prolonged use.

## 1. Requirements

- Crazyflie drones with one marker each.
- Crazyradio PA radios matching the configured radio URIs.
- An OptiTrack system streaming raw unlabeled drone markers and named obstacles.
- A computer with ROS 2 and this workspace built, including the CBF optimization
  dependencies from the [workspace setup](../README.md#host-software-and-build).

## 2. Communication

<p align="center">
  <img src="./images/CF advanced comm diagram - Velocity control.png" width="800" />
</p>

The tracking node associates markers with drone names. The server forwards
positions and commands through each drone's configured radio.

**Note:**

- `/cfN/state_estimate` supplies controller feedback and peer positions.
- `/poses` supplies named external obstacle positions in the `mocap` frame.
- The CBF adjusts the controller's XY velocity before publishing
  `/cfN/cmd_velocity_world`; vertical velocity and yaw rate pass through.

## 3. Setup

In [crazyflie_single_marker.yaml](../crazyflie_control/config/crazyflie_single_marker.yaml),
set radio URIs, **enable only the drones you intend to fly**, and set each
`initial_position` to its measured starting position in mocap coordinates (metres).
Place each drone near that position. Keep the supervisor log enabled and
**enable state-estimate publishing**:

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
assets for single-marker tracking, but keep the obstacle rigid bodies enabled.

**Before launching, configure both of these in the CBF launch file:**

1. Assign an absolute world `[x, y, z]` goal in metres for **every enabled drone**
   in the [goals dictionary](../crazyflie_control/launch/swarm_cbf_velocity_control.launch.py#L39).
   The examples currently cover only `cf1` and `cf6`; add or uncomment entries
   to match your inventory. Goal Z must fit the flight bounds, whose upper limit
   is measured ground + `takeoff_height` + 0.5 m.
2. Set [obstacle_names](../crazyflie_control/launch/swarm_cbf_velocity_control.launch.py#L75)
   to the exact names published on `/poses` (currently `pipe2` and `pipe3`).
   All listed obstacles must appear together in fresh pose messages in the
   selected frame. Use `[]` for peer separation only; enabled drones are
   included automatically.

Run commands from `ros2_ws` and source the workspace in each terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

After editing source launch or YAML files, rebuild `crazyflie_control` and source
the workspace again so the installed configuration includes your changes.

## 4. Run

**Start the server in terminal 1:**

```bash
ros2 launch crazyflie_control server_single_marker.launch.py \
  mocap_forward_rate_hz:=20 state_log_rate_hz:=20
```

Wait for tracking and server initialization. `mocap_forward_rate_hz` caps radio
position forwarding; `state_log_rate_hz` sets state publication (20 Hz here).
These rates are independent and both contribute to radio traffic.

**Optional connection check in terminal 2:**

```bash
ros2 launch crazyflie_control connection_benchmark.launch.py \
  state_log_rate_hz:=20
```

Check that every enabled drone publishes fresh state near the expected 20 Hz,
without stale or missing data. The benchmark sends zero-velocity traffic by
default. **Stop this launch with Ctrl-C and wait for it to exit before starting
terminal 3.**

**Start the flight in terminal 3 (keep terminal 1 running):**

```bash
ros2 launch crazyflie_control swarm_cbf_velocity_control.launch.py control_rate_hz:=20
```

The mission automatically arms after readiness checks, including obstacle poses.
Important arguments for this launch:

| Argument | Default / purpose |
| --- | --- |
| `goals.cfN` | Absolute world XYZ goal; configure every enabled drone in the launch file |
| `obstacle_names` | `[pipe2, pipe3]`; use names from `/poses`, or `[]` for peers only |
| `cbf_distance`, `cbf_alpha` | 0.35 m planar separation; 0.25 /s approach/escape gain |
| `obstacle_timeout` | 2 s maximum age of a complete external obstacle map |
| `tracking_duration` | 30 s moving toward/holding goals before landing |
| `takeoff_height` | 0.5 m above each drone's measured ground |
| `takeoff_duration`, `land_duration` | 3 s ascent/descent references; landing waits for touchdown |
| `control_rate_hz`, `state_timeout` | 20 Hz (supported: 20–100 Hz); 0.35 s maximum state age |
| `max_horizontal_speed`, `max_vertical_speed` | Both 1 m/s; the XY limit is enforced inside the CBF optimization |
| `crazyflies_yaml_file`, `frame_id` | Same inventory as server; frame defaults to `mocap` |
| `share_tracking_controller` | `true`: share the nominal controller; `false`: one per drone |
| `command_mode` | Only `velocity` is supported |
| `rviz` | `true`; set `false` to disable RViz and the position/ID/trail renderer |

Use `name:=value` overrides or `--show-args` to list all launch arguments.

## 5. Flight Sequence

1. Check enabled drones, fresh state/supervisor feedback and all named obstacles.
2. Arm and climb above each drone's measured ground.
3. Move toward each fixed goal while holding takeoff yaw and filtering XY commands.
4. After `tracking_duration`, land at the current XY positions, confirm motor
   stop and disarm, even if some goals have not been reached.

Takeoff and normal landing use an independent default
[velocity PD](../crazyflie_control/crazyflie_control/lib/flight_control.py) per drone.
Your tracking controller runs only in step 3; the CBF filters XY commands during
takeoff, tracking and normal landing. Missing obstacle poses prevent arming.
If obstacle data becomes stale, nominal XY motion stops, but separation
corrections can still move drones away from the last known obstacles.
On failure or Ctrl-C, the mission attempts onboard landing recovery; keep the
server running until cleanup finishes.

## 6. Code and custom controllers

- [swarm_cbf_velocity_control.launch.py](../crazyflie_control/launch/swarm_cbf_velocity_control.launch.py):
  goals, obstacle names and launch defaults.
- [swarm_cbf_velocity_control.py](../crazyflie_control/crazyflie_control/swarm_cbf_velocity_control.py):
  main mission logic, goal targets, obstacle updates and `filter_commands()`.
- [cbf.py](../crazyflie_control/crazyflie_control/lib/cbf.py):
  shared CBF optimizer for horizontal velocities.
- [swarm_flight.py](../crazyflie_control/crazyflie_control/lib/swarm_flight.py):
  shared readiness, arming, takeoff, landing and recovery logic.

Implement the `Controller` interface in
[flight_control.py](../crazyflie_control/crazyflie_control/lib/flight_control.py):
set `command_mode = 'velocity'` and return `VelocityCommand` from
`compute(state, target, dt)` (world XYZ velocity in m/s, yaw rate in rad/s).
Return your controller from `create_tracking_controller(drone)` and keep
`filter_commands()` to retain CBF filtering. Override `trajectory(t, states)`
for moving targets. Use `reset()` for controller history; with sharing enabled,
keep that history keyed by `state.drone_name`.
