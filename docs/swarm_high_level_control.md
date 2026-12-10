# Swarm High-Level Control

By the end of this guide, you will be able to fly a swarm of Crazyflies using
high-level commands. You will generate and upload a shared trajectory, then run
the takeoff, flight and landing sequence. You can use the provided trajectory
generator or supply your own trajectory files.

Each drone follows the trajectory with its onboard controller while the computer
keeps sending motion-capture position updates.

## !!! IMPORTANT:
- Before another run, return the drones to their configured starting positions and
restart the server to repeat marker association and estimator reset.
- A single marker provides position only, so drone's yaw may drift when hovering but can be corrected by onboard state estimator during horizontal acceleration.
- If the same code behaves differently on subsequent runs, try unplugging and reconnecting all Crazyradio PA dongles, as they sometimes behave unexpectedly after prolonged use.

## 1. Requirements

- Crazyflie drones with one marker each.
- Crazyradio PA radios matching the configured radio URIs.
- An OptiTrack system streaming raw unlabeled markers over NatNet.
- A computer with ROS 2 and this workspace built.

## 2. Communication

<p align="center">
  <img src="./images/CF%20basic%20comm%20diagram%20-%20HL%20control.png" width="800" />
</p>

The tracking node associates markers with drone names. The C++ server forwards
positions through each drone's configured radio, channel, and data rate.

## 3. Setup

In [crazyflie_single_marker.yaml](../crazyflie_control/config/crazyflie_single_marker.yaml),
set radio URIs, **enable only the drones you intend to fly**, and set each
`initial_position` to its measured starting position in mocap coordinates (metres).
Place each drone near that position so the tracker can identify its marker. Furthermore, **remember to disable Crazyflie's state-estimate publishing** to avoid overloading the radio network by commenting these lines in the YAML file:

```yaml
# state_estimate:
#     frequency: 50  # Hz; server launch overrides with state_log_rate_hz
#     # Position (mm), compressed quaternion, velocity (mm/s), gyro (mrad/s).
#     vars: [stateEstimateZ.x, stateEstimateZ.y, stateEstimateZ.z,
#             stateEstimateZ.quat, stateEstimateZ.vx, stateEstimateZ.vy, stateEstimateZ.vz,
#             stateEstimateZ.rateRoll, stateEstimateZ.ratePitch, stateEstimateZ.rateYaw]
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

Generate and preview the trajectory:

```bash
ros2 run crazyflie_control generate_trajectory --altitudes 1 --height 1.0 --visualize
```

This saves a shared 0.5 m square path in `trajectories/trajectory.csv` and takeoff
heights in `trajectories/trajectory.yaml`, relative to the current directory.
This example uses one layer, 1 m above each drone's starting Z. Increase
`--altitudes` for multiple layers; `--altitude-spacing` defaults to 0.15 m.
The current generator expects entries `cf1` through `cf40`, including disabled
drones; only enabled drones receive flight commands. Write your own custom trajectory generator instead for futher use cases. The trajectory CSV contains a duration followed by eight polynomial coefficients for each of x, y, z and yaw (33 columns); position uses metres and yaw uses radians.

**Start the server in terminal 1:**

```bash
ros2 launch crazyflie_control server_single_marker.launch.py mocap_forward_rate_hz:=20
```

Wait for tracking and server initialization. Each Crazyflie uses its streamed
ground-truth position as a measurement to correct its onboard state estimates.
Use `mocap_forward_rate_hz` to adjust the forwarding rate. For this setup, try
20–100 Hz for 1–4 drones or 5–20 Hz for larger swarms. Tune the rate experimentally
and reduce it if control commands become less responsive.
`mocap_forward_rate_hz` caps C++ server-to-radio forwarding at 20 Hz by default;
`0` forwards every received frame. **The Motion Capture Tracking node publishes
poses and TF transforms at the mocap rate (approximately 240 Hz in this setup),
so forwarding every frame can heavily load the radio network.** This parameter
does not change the mocap capture rate.

**Start the flight in terminal 2:**

```bash
ros2 launch crazyflie_control swarm_high_level_control.launch.py timescale:=1.0
```

The launch reads the generated CSV and matching YAML and opens RViz. Use
`rviz:=false` to disable visualization or `trajectory_file:=/absolute/path/trajectory.csv`
to select another trajectory. `timescale` multiplies trajectory duration:
`2.0` takes twice as long and flies at half speed. Use a positive value.

## 5. Flight Sequence

The server starts tracking enabled drones and resets their onboard Kalman
estimators during connection. The flight script then:

1. Loads the trajectory and heights, selects enabled drones, and verifies their
   names and radio URIs against the running server.
2. Uploads the shared trajectory to those drones.
3. Checks mocap positions for 2 seconds, rejecting missing, invalid, or stale
   data (older than 0.5 seconds) and drift exceeding 2 cm.
4. Arms, takes off, and moves each drone to its trajectory start position.
5. Starts onboard trajectory execution relative to each drone's position.
6. Sends landing commands, then disarms.

Flight commands address enabled drones individually. The position check runs
before arming; it does not monitor the entire flight or verify onboard estimator
convergence.

## 6. Code and custom controllers

- [swarm_high_level_control.launch.py](../crazyflie_control/launch/swarm_high_level_control.launch.py):
  trajectory path, timing, inventory and RViz options.
- [swarm_high_level_control.py](../crazyflie_control/crazyflie_control/swarm_high_level_control.py):
  main mission logic, trajectory upload, position checks, takeoff and landing.
- [generate_trajectory.py](../crazyflie_control/crazyflie_control/generate_trajectory.py):
  waypoint generation and export of the trajectory CSV and takeoff-height YAML.

To change the path, pass repeated `--waypoint X Y Z` arguments to the generator
or write your own generator using the CSV format described above. Keep a matching
YAML with `takeoff_heights` for every enabled drone, then select the CSV with
`trajectory_file:=/absolute/path/trajectory.csv`.

Tracking runs onboard. Select the firmware controller through
`all.firmware_params.stabilizer.controller` in
[crazyflie_single_marker.yaml](../crazyflie_control/config/crazyflie_single_marker.yaml)
(currently `1`, PID). A custom onboard controller requires firmware changes.
For a custom Python controller (e.g. a learned controller), use the
[velocity](swarm_velocity_control.md#6-code-and-custom-controllers) or
[body-rate](swarm_body_rate_thrust_control.md#6-code-and-custom-controllers)
mission's `create_tracking_controller(drone)` hook.
