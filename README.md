# Crazyflie flight control with ROS 2

ROS 2 Humble workspace for motion-capture-based Crazyflie flight, from onboard
PID position control to offboard body-rate and thrust controllers.

The source checkout belongs in `ros2_ws/src`; run build and flight commands from
`ros2_ws`. The main packages are:

| Directory | Purpose |
| --- | --- |
| [crazyflie_control](crazyflie_control) | Flight demos, configuration, CBF avoidance, and replaceable offboard controllers |
| [crazyswarm2](crazyswarm2) | ROS interfaces, Python API, and locally modified C++/Python radio servers |
| [motion_capture_tracking](motion_capture_tracking) | Motion capture input and named `/poses` output |
| [docs](docs) | Control theory, conventions, configuration, and demo guides |

## Installation

### Host software and build

Use Ubuntu 22.04, Python 3.10, and
[ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
Connect a Crazyradio and make the motion capture server reachable from this PC.
The bundled configuration uses VRPN at `192.168.1.141` and the `mocap` frame.

After placing this source checkout at `ros2_ws/src`:

```bash
cd /your/path/to/ros2_ws
source /opt/ros/humble/setup.bash

sudo apt update
sudo apt install build-essential cmake git python3-pip python3-rosdep \
  python3-colcon-common-extensions libboost-program-options-dev libusb-1.0-0-dev
python3 -m pip install --user rowan transforms3d cvxpy clarabel ecos scs
python3 -m pip install --user --upgrade cfclient cflib

# Run `sudo rosdep init` once if rosdep has never been initialized on this PC.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble

colcon build --base-paths src --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

An exported source archive must already include the recursive dependencies under
both repositories' `deps` directories. Build the bundled server sources: the
body-rate demos depend on their parameter forwarding, logging, and backend
identity support. See also the upstream
[Crazyswarm2 installation guide](https://imrclab.github.io/crazyswarm2/installation.html).

**First-time USB setup (Linux):** Before using Crazyradio or connecting a
Crazyflie over USB for the first time on this PC, grant your user USB access by
following [Bitcraze's USB permissions guide](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/usb_permissions/).
The guide covers joining the `plugdev` group, installing the udev rules, and
reloading them so connections work as your normal user without `sudo`. Log out
and back in after changing group membership.

Add `$HOME/.local/bin` to your `PATH` if `cfclient` is unavailable after the user installation.

### Firmware and drone ID

**Upgraded firmware: `2026.08`.** This is the firmware version recorded for this
setup; the local firmware source checkout is also tagged `2026.08`.
Obtain the matching Crazyflie 2.x `cf2.bin` from the
[2026.08 release](https://github.com/bitcraze/crazyflie-firmware/releases/tag/2026.08)
or build it from that tag.

Flash an available binary from a terminal, using the drone's **current** URI:

```bash
python3 -m pip install --user --upgrade cfclient cflib

# Run in the directory containing cf2.bin. Example: cf3, channel 80, 2 Mbit/s.
python3 -m cfloader flash cf2.bin stm32-fw -w radio://0/80/2M/{YOUR_DRONE_ID}
# YOUR_DRONE_ID default is E7E7E7E7E7
```

Replace the binary path and URI with the ones for your drone. Close cfclient and
the ROS radio server before flashing. `stm32-fw` updates the flight MCU;
other MCU/deck firmware uses separate targets. The
[firmware guide](docs/firmware.md) covers warm boot, manual bootloader recovery,
and checking the result, following [Bitcraze's cfloader instructions](https://www.bitcraze.io/documentation/repository/crazyflie-clients-python/master/functional-areas/cfloader/).

![Firmware flashing progress in the terminal](docs/images/firmware%20upgrading%20progress.png)

**Assign each drone its ID in cfclient before running the demos.** Run `cfclient`,
connect to the drone, open **Connect → Configure 2.x**, and set its channel,
data rate, and unique radio address. Write the settings and restart the drone.
For this inventory, `cf3` uses channel `80`, data rate `2M`, and address
`E7E7E7E703`. Match the address in
[crazyflies.yaml](crazyflie_control/config/crazyflies.yaml) and name its mocap rigid
body `cf3`. See the [ID assignment table](docs/firmware.md#assign-drone-ids-in-cfclient)
and [Bitcraze's cfclient guide](https://www.bitcraze.io/documentation/repository/crazyflie-clients-python/master/userguides/userguide_client/).

## Basic drone control with PID

Read [Drone dynamics, cascaded PID controller, units, and sign conventions](docs/pid_control.md)
before selecting a control interface. It explains:

- How thrust and attitude produce acceleration, and how the motor mixer acts on rate corrections.
- The position → velocity → attitude → angular-rate PID cascade and which loops each demo uses.
- World/body frames, firmware pitch, yaw signs, degrees versus radians, and raw thrust values.
- The offboard PID gains, saturation limits, and differences from the onboard controller.

## Configuration files

| File | Configure here |
| --- | --- |
| [crazyflies.yaml](crazyflie_control/config/crazyflies.yaml) | Robot names/URIs, robot type, estimator/controller, logging, reference frame |
| [motion_capture.yaml](crazyflie_control/config/motion_capture.yaml) | VRPN hostname, tracking backend, marker layouts, frame and QoS |
| [demos.yaml](crazyflie_control/config/demos.yaml) | Basic mission heights/durations, rectangle size, velocity waypoints, CBF target and obstacle names |
| [crazyflie.rviz](crazyflie_control/rviz/crazyflie.rviz) | RViz displays for the CBF demo |

The [configuration guide](docs/configuration.md) explains overrides and the exact
state log layout. The server enables exactly one selected inventory entry;
use the same `crazyflie_id` for the server and mission. Both `cf3` and `3` select `cf3`.

## Demos

### Start the server and inspect feedback

Source ROS and the workspace in **each terminal**:

```bash
cd /your/path/to/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

In terminal 1, start the server and mocap:

```bash
ros2 launch crazyflie_control server.launch.py state_log_rate_hz:=100 crazyflie_id:=cf3 
```

In terminal 2, inspect the estimator before flight, then stop the monitor:

```bash
ros2 launch crazyflie_control state_estimate_monitor.launch.py crazyflie_id:=cf3
```

Run one mission at a time in terminal 2. Start with the drone resting on its
landing surface; takeoff begins automatically after the mission's setup checks.
Keep the server running through landing and cleanup.

### Basic takeoff, hover, and land

```bash
ros2 launch crazyflie_control takeoff_hover_land.launch.py \
  crazyflie_id:=cf3 takeoff_height:=0.5 hover_duration:=3.0
```

Uses onboard PID control, climbs relative to its initial ground estimate, holds
the measured position, then lands. [Details](docs/demos.md#basic-takeoff-hover-and-land).

### Position offset control

```bash
ros2 launch crazyflie_control move_in_pattern.launch.py \
  crazyflie_id:=cf3 rectangle_length:=1.0 rectangle_width:=0.6 use_led_ring:=false
```

Sends relative world-frame position offsets around a rectangle, moves to its
center, and lands. Enable the LED option when a ring deck is fitted.
[Details](docs/demos.md#position-offset-control).

### Velocity control

```bash
ros2 launch crazyflie_control vel_cmd_demo.launch.py crazyflie_id:=cf3
```

Streams world-frame velocity commands toward **absolute mocap waypoints**, then
turns at each waypoint. Review and edit the bundled route for your flight area
before starting it. [Details and a custom route](docs/demos.md#velocity-control).

### CBF obstacle avoidance

The default mission climbs to absolute `z = 1.0 m`, filters planar velocity using
tracked obstacles, and lands at goal `[2.4, -2.4] m`.

Set the target with `target_position:="[x, y]"`, using absolute coordinates in
metres in the mocap frame. For example, to fly to `[1.0, -1.0] m`:

```bash
ros2 launch crazyflie_control cbf_rviz.launch.py \
  crazyflie_id:=cf3 target_position:="[1.0, -1.0]" \
  obstacle_names:="[box1, box2, box3]"
```

The default target is `[2.4, -2.4]`; changing it for another mission needs no
source edit or rebuild. Altitude and clearance remain source constants.
[Parameters, equations, visualization, and landing](docs/demos.md#cbf-obstacle-avoidance).

### Advanced: body-rate and thrust control

```bash
ros2 launch crazyflie_control body_rate_hover_simple.launch.py \
  crazyflie_id:=cf3 takeoff_height:=0.5 hover_duration:=3.0

# Run separately, after the hover mission has exited:
ros2 launch crazyflie_control body_rate_circle_demo.launch.py \
  crazyflie_id:=cf3 takeoff_height:=0.5 circle_radius:=0.2 tracking_duration:=10.0
```

Python closes the outer loops and sends rate requests plus raw thrust; firmware
retains the inner rate loop. These missions require the **C++ backend**, fresh
mocap, state estimates, and supervisor feedback. Firmware treats the yaw-rate
request through its yaw-angle loop. See [body-rate control and extending a new
controller](docs/body_rate_control.md) for the interface, lifecycle, and a complete
extension example.

## Software checks

```bash
colcon test --packages-select crazyflie_control --event-handlers console_direct+
colcon test-result --test-result-base build/crazyflie_control --verbose
```

These checks exercise controller and mission behavior without a radio or a
flight. See [demo operation and stopping](docs/demos.md#landing-and-stopping)
for the per-drone emergency service and controller recovery behavior.
