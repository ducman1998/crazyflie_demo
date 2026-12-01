# Swarm Velocity Control


## !!! IMPORTANT:
+ Before another run, return the drones to their configured starting positions and
restart the server to repeat marker association and estimator reset.
+ A single marker provides position only, so drone's yaw may drift when hovering but can be corrected by onboard state estimator during horizontal acceleration.

## 1. Requirements

- Crazyflie drones with one marker each.
- Crazyradio PA radios matching the configured radio URIs.
- An OptiTrack system streaming raw unlabeled markers over NatNet.
- A computer with ROS 2 and this workspace built.

## 2. Communication

<p align="center">
  <img src="./images/CF advanced comm diagram - Velocity control.png" width="800" />
</p>

The tracking node associates markers with drone names. The C++ server forwards
positions/control commands through each drone's configured radio, channel, and data rate. 

**Note:**

- `cmd_topic` is the command topic subscribed to by the C++ server. For
  velocity control, it is `/cfN/cmd_velocity_world` (global frame, N = 1, 2, ...). For body-rate
  control, it is `/cfN/cmd_vel_legacy` (body frame).
- The drones publish their estimated state on `/cfN/state_estimate`. Use this
  topic to monitor their state or provide feedback to a controller.

## 3. Setup

In [crazyflie_single_marker.yaml](../crazyflie_control/config/crazyflie_single_marker.yaml),
set radio URIs, **enable only the drones you intend to fly**, and set each
`initial_position` to its measured starting position in mocap coordinates (metres).
Place each drone near that position so the tracker can identify its marker. Furthermore, **remember to enable** Crazyflie's state-estimate publishing to have estimated drone position + attitude + velocity available by uncommenting these lines in the YAML file:
```yaml
state_estimate:
    frequency: 50  # Hz; server launch overrides with state_log_rate_hz
    # Position (mm), attitude (deg), then velocity (mm/s).
    vars: [stateEstimateZ.x, stateEstimateZ.y, stateEstimateZ.z,
            stabilizer.roll, stabilizer.pitch, stabilizer.yaw,
            stateEstimateZ.vx, stateEstimateZ.vy, stateEstimateZ.vz]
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
ros2 launch crazyflie_control server_single_marker.launch.py mocap_forward_rate_hz:=20 state_log_rate_hz:=20
```

+ Wait for tracking and server initialization. 
+ Each Crazyflie uses its streamed
ground-truth position as a measurement to correct its onboard state estimates.
Use `mocap_forward_rate_hz` to adjust the forwarding rate. For this setup, try
20–100 Hz for 1–4 drones or 5–20 Hz for larger swarms. Tune the rate experimentally
and reduce it if control commands become less responsive.
`mocap_forward_rate_hz` caps C++ server-to-radio forwarding at 20 Hz by default;
`0` forwards every received frame. **The Motion Capture Tracking node publishes
poses and TF transforms at the mocap rate (approximately 240 Hz in this setup),
so forwarding every frame can heavily load the radio network.** This parameter
does not change the mocap capture rate.
+ The state log rate (`state_log_rate_hz`) determines how often the drone's state is logged to topic `/cfN/state_estimate`. The default is 20 Hz. The state log rate should be less than or equal to the mocap forward rate. Set this value carefully, as a high state log rate can overload the radio network (that mean your drone might not receive your commands) and cause packet loss and swarm unstable & crashing behavior.

**Start the flight in terminal 2:**

```bash
ros2 launch crazyflie_control swarm_velocity_control.launch.py control_rate_hz:=20
```

## 5. Flight Sequence
