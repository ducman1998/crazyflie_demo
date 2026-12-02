# Crazyflie swarm control with a single marker

This branch is specifically designed for **swarm control with one motion-capture
marker per drone**, using ROS 2 Humble and OptiTrack/NatNet.

For firmware upgrades, drone ID setup, or drone control using rigid-body tracking,
refer to the [main branch documentation](https://github.com/ducman1998/crazyflie_demo/tree/main/docs):
[firmware and drone IDs](https://github.com/ducman1998/crazyflie_demo/blob/main/docs/firmware.md),
[rigid-body configuration](https://github.com/ducman1998/crazyflie_demo/blob/main/docs/configuration.md)
and [flight demos](https://github.com/ducman1998/crazyflie_demo/blob/main/docs/demos.md).

## Guides

| Document | Main points |
| --- | --- |
| [Swarm high-level control](docs/swarm_high_level_control.md) | Generate and upload a shared trajectory for onboard execution; configure single-marker tracking and run the mission. |
| [Swarm velocity control](docs/swarm_velocity_control.md) | Run an offboard velocity-controlled square flight; check state feedback and replace the tracking controller. |
| [Swarm body-rate and thrust control](docs/swarm_body_rate_thrust_control.md) | Run a square flight using body rates and thrust; configure firmware parameter loading and custom controllers. |
| [Swarm CBF velocity control](docs/swarm_cbf_velocity_control.md) | Assign each drone a goal and name external obstacles; filter velocity commands for obstacle and peer separation. |
| [PID controllers and motor commands](docs/pid_controllers.md) | Understand velocity PD, cascaded PID, constant gains, and the firmware path from setpoints to each motor's PWM. |

## Workspace layout

The source checkout belongs in `ros2_ws/src`; run build and flight commands from
`ros2_ws`. The main packages are:

| Directory | Purpose |
| --- | --- |
| [crazyflie_control](crazyflie_control) | Flight demos, configuration, CBF avoidance, and replaceable offboard controllers |
| [crazyswarm2](crazyswarm2) | ROS interfaces, Python API, and locally modified C++/Python radio servers |
| [motion_capture_tracking](motion_capture_tracking) | Motion capture input and named `/poses` output |
| [docs](docs) | Single-marker swarm guides and PID controller reference |

## Installation

### Host software and build

Use Ubuntu 22.04, Python 3.10, and
[ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
Connect a Crazyradio and make the motion capture server reachable from this PC.
The bundled single-marker configuration uses OptiTrack/NatNet and the `mocap` frame.

After placing this source checkout at `ros2_ws/src`:

```bash
cd /your/path/to/ros2_ws
source /opt/ros/humble/setup.bash

sudo apt update
sudo apt install build-essential cmake git python3-pip python3-rosdep \
  python3-colcon-common-extensions libboost-program-options-dev libusb-1.0-0-dev
python3 -m pip install --user transforms3d cvxpy

# Run `sudo rosdep init` once if rosdep has never been initialized on this PC.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble

colcon build --base-paths src --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

**First-time USB setup (Linux):** Before using Crazyradio or connecting a
Crazyflie over USB for the first time on this PC, grant your user USB access by
following [Bitcraze's USB permissions guide](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/usb_permissions/).

### Drone configuration

The recorded firmware version for this setup is `2026.08`; upgrade and ID
assignment instructions are in the main branch guides linked above.
Give each drone a unique radio address and match its channel, data rate and
address in
[crazyflie_single_marker.yaml](crazyflie_control/config/crazyflie_single_marker.yaml).
Set its measured `initial_position` for single-marker association and enable
only the drones you intend to fly.

## Swarm workflows

This branch keeps five missions, the single-marker server, and two debugging
launches. Configure enabled drones and measured starting positions in
[crazyflie_single_marker.yaml](crazyflie_control/config/crazyflie_single_marker.yaml)
and the OptiTrack host in
[motion_capture_single_marker.yaml](crazyflie_control/config/motion_capture_single_marker.yaml).
Mission settings are launch arguments rather than a separate demo YAML.

Source ROS and the workspace in each terminal, then start the server:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch crazyflie_control server_single_marker.launch.py
```

For a takeoff, hover and landing mission, run in another terminal:

```bash
ros2 launch crazyflie_control swarm_takeoff_hover_land.launch.py
```

The offboard missions start automatically after readiness checks. RViz opens by default; `rviz:=false` disables it.
For the other missions, follow the matching guide above for its server options,
launch commands and controller settings.

Debug the existing server using:

```bash
ros2 launch crazyflie_control state_estimate_monitor.launch.py crazyflie_id:=cf1
ros2 launch crazyflie_control connection_benchmark.launch.py 
```

The monitor reads one drone's estimated state. The benchmark reports traffic
for all enabled drones; its default `send_zero_velocity:=true` also generates
zero-velocity traffic for a bench test.

See the [package guide](crazyflie_control/README.md) for shared configuration,
launch arguments and debugging options.

## Software checks

```bash
colcon test --packages-select crazyflie_control --event-handlers console_direct+
colcon test-result --test-result-base build/crazyflie_control --verbose
```

Tests exercise the controllers, telemetry, launch configuration, visualization,
and simulated missions without a radio backend.
