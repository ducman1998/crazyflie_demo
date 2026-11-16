# Flight demos

[Back to README](../README.md) · [Configuration](configuration.md) ·
[PID and conventions](pid_control.md)

## Shared startup

Build the workspace and configure the drone ID as described in the README.
Source the environment in every terminal:

```bash
cd /home/johnvo/workspace/Crazyflie/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Start the server in terminal 1 and leave it running through the mission's cleanup:

```bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf3
```

The default `cpp` backend starts the modified C++ radio server and the mocap node.
`crazyflie_id:=3` also selects `cf3`. Match the mission ID to the server ID.
Close other applications using that radio connection.

Inspect telemetry from terminal 2 before running a mission:

```bash
ros2 launch crazyflie_control state_estimate_monitor.launch.py crazyflie_id:=cf3
ros2 topic echo /poses --once --qos-reliability best_effort
```

Run the two checks separately, stopping the monitor with Ctrl-C first. Confirm
the named drone's position, axis orientation, and ground altitude. The monitor
labels attitude as legacy RPY; pitch is still in the firmware convention.
Start each mission with the drone resting on its landing surface, since its
initial estimator altitude becomes the touchdown reference. Run one command
source for the selected drone at a time.

## Basic takeoff, hover, and land

```bash
ros2 launch crazyflie_control takeoff_hover_land.launch.py \
  crazyflie_id:=cf3 takeoff_height:=0.5 takeoff_duration:=2.0 \
  hover_duration:=3.0 land_duration:=2.0
```

[takeoff_hover_land.py](../crazyflie_control/crazyflie_control/takeoff_hover_land.py)
waits for state feedback, arms, and requests an onboard takeoff trajectory to
`initial_ground_z + takeoff_height`. It then requests the measured position as
its hold target, waits, and lands at `initial_ground_z + land_height`.
The supplied `land_height` is `0.04 m`. All stabilization loops are onboard.

Default launch values are a `1.0 m` relative takeoff, `2 s` takeoff, `3 s` hover,
and `2 s` landing. The heading hold uses the existing high-level go-to path;
see its [yaw-unit limitation](pid_control.md#high-level-go-to-yaw-mismatch-in-the-current-source).

## Position offset control

```bash
ros2 launch crazyflie_control move_in_pattern.launch.py \
  crazyflie_id:=cf3 takeoff_height:=0.5 rectangle_length:=1.0 \
  rectangle_width:=0.6 edge_duration:=5.0 use_led_ring:=false
```

[move_in_pattern.py](../crazyflie_control/crazyflie_control/move_in_pattern.py)
uses the per-drone `/cf3/go_to` service with `relative=true`. Its sequence of
XYZ offsets is:

| Step | Offset in world coordinates, m |
| --- | --- |
| First edge | `[length, 0, 0]` |
| Second edge | `[0, width, 0]` |
| Third edge | `[-length, 0, 0]` |
| Fourth edge | `[0, -width, 0]` |
| Move to center | `[length/2, width/2, 0]` |

The rectangle is aligned to mocap axes. Changing the drone's heading does not
rotate those offsets into its body frame. Firmware adds each relative offset
to the current planned position. The demo waits `edge_duration` between requests,
then lands at the center.

With an LED ring, use `use_led_ring:=true` (the default) to color the four edges
red, green, blue, and yellow. Without a ring, set it false so ring-parameter
writes are skipped. The demo intends to preserve its initial heading on the
edges and turn toward the rectangle diagonal at the center; that yaw behavior
shares the [go-to unit mismatch](pid_control.md#high-level-go-to-yaw-mismatch-in-the-current-source).

## Velocity control

```bash
ros2 launch crazyflie_control vel_cmd_demo.launch.py \
  crazyflie_id:=cf3 max_speed:=0.3 heading_change_deg:=90.0
```

[vel_cmd_demo.py](../crazyflie_control/crazyflie_control/vel_cmd_demo.py) uses
onboard takeoff, then publishes `VelocityWorld` messages on
`/cf3/cmd_velocity_world`. Its waypoint controller is:

```math
v_{\mathrm{cmd}} = \operatorname{clip}\left(
\begin{bmatrix}1.5\\1.5\\2.5\end{bmatrix}\odot(x_{\mathrm{goal}}-x)
-\begin{bmatrix}0.25\\0.25\\0.15\end{bmatrix}\odot v,
-v_{\max},v_{\max}\right).
```

Position and velocity are measured in the world frame; the damping term uses
logged estimator velocity. The bound is applied **per axis**, so diagonal speed
can exceed `max_speed`. At each waypoint, it commands zero linear velocity and
turns by `heading_change_deg`, using wrapped yaw error and measured yaw-rate
damping. `yaw_rate` on this interface is in deg/s.

| Setting | Default |
| --- | --- |
| Controller rate | 20 Hz |
| Relative takeoff height | 1.0 m |
| Per-axis velocity bound | 1.0 m/s |
| Position tolerance | 0.1 m in 3D |
| Heading change at each waypoint | +90° |
| Yaw-rate bound | 90 deg/s |
| Waypoint / rotation timeout | 30 s / 5 s |

The bundled route is **absolute** in the mocap frame:
`[3,0,1] → [3,-1.5,1.5] → [4.5,-0.75,1] → [4.5,0.75,1.5] → [3,0,1]` metres.
Takeoff height is relative to ground, but waypoint `z` is absolute. Review the
entire route against the calibrated room coordinates before starting.

To use another route, copy the bundled parameter file and edit `waypoints`:

```bash
cp src/crazyflie_control/config/demos.yaml /tmp/my_demos.yaml
```

For example, if the measured starting location is near `[0,0,0] m`, this section
defines a small route at absolute `z = 0.5 m`:

```yaml
vel_cmd_demo:
  ros__parameters:
    waypoints: [0.0, 0.0, 0.5, 0.3, 0.0, 0.5, 0.0, 0.0, 0.5]
    position_tolerance: 0.08
    phase_timeout: 30.0
```

```bash
ros2 launch crazyflie_control vel_cmd_demo.launch.py crazyflie_id:=cf3 \
  params_file:=/tmp/my_demos.yaml takeoff_height:=0.5 max_speed:=0.3
```

After the final turn, the mission sends a neutral velocity command, releases
streaming setpoint priority, and requests an onboard landing. The onboard
velocity, attitude, and rate PIDs remain active throughout velocity control.

## CBF obstacle avoidance

```bash
ros2 launch crazyflie_control cbf_rviz.launch.py \
  crazyflie_id:=cf3 target_position:="[1.0, -1.0]" \
  obstacle_names:="[box1, box2, box3]"
```

This launch starts the controller and RViz; start the radio server separately.
For the same mission without RViz, append `rviz:=false`. The package provides
`cbf_rviz.launch.py`; there is currently no `cbf.launch.py` file.

[cbf.py](../crazyflie_control/crazyflie_control/cbf.py) uses `crazyflie_py` and
CVXPY. It sends world velocity commands through velocity takeoff, planar goal
tracking with independent vertical feedback, and finally an onboard landing.

| Setting | Current value / location |
| --- | --- |
| Takeoff and hold altitude | Absolute `z = 1.0 m`, `TAKEOFF_ALTITUDE` |
| Planar goal | Default absolute `[2.4, -2.4] m`, launch/ROS parameter `target_position` |
| Planar speed bound | 0.25 m/s, `MAX_SPEED` |
| Obstacle center clearance | 0.5 m, `D_OBS` |
| Barrier gain | 0.25, `ALPHA` |
| Goal tolerance | 0.25 m, `GOAL_THRESHOLD` |
| Control rate | 50 Hz, launch/ROS parameter `control_rate_hz` |
| Obstacle names | `box1`, `box2`, `box3`, launch/ROS parameter `obstacle_names` |

The target, rate, and obstacle names are parameters. `target_position` contains
exactly two finite values `[x, y]` in metres in the mocap frame. Use decimal
values such as `[1.0, -1.0]` so ROS treats the list as a floating-point array.
The controller reads the target at startup and uses it for goal seeking, the
RViz goal marker, and automatic landing when the goal is reached. Invalid
targets are rejected before arming. Review the target against the calibrated
flight area, then launch a new mission with your chosen `target_position`.
Changing this argument needs no source edit or rebuild.

You can also set `target_position: [1.0, -1.0]` in the `cbf_node.ros__parameters`
section of a custom YAML file. The launch argument overrides the file value,
including when the launch uses its default. To use the YAML target directly,
run the executable with the matching node name:

```bash
ros2 run crazyflie_control cbf --ros-args -r __node:=cbf_node \
  --params-file /absolute/path/my_demos.yaml -p crazyflie_id:=cf3
```

Altitude remains a separate `TAKEOFF_ALTITUDE` constant in
[cbf.py](../crazyflie_control/crazyflie_control/cbf.py). To change it or the
clearance, edit the relevant constant, rebuild, and source the updated workspace:

```bash
colcon build --packages-select crazyflie_control
source install/setup.bash
```

The planar filter starts from `v_des = K_ATT × (goal - position)` and minimizes
`||v - v_des||²` subject to `||v||₂ ≤ MAX_SPEED` and, for each nearby obstacle:

```math
h_i = \|x_{xy}-o_i\|-D_{\mathrm{OBS}},\qquad
\frac{(x_{xy}-o_i)^T}{\|x_{xy}-o_i\|}v \geq -\alpha h_i.
```

This is a stationary-obstacle, planar velocity model. It uses up to the ten
nearest obstacle centers, ignores their height and physical shape, and applies
no obstacle-velocity term. Select clearance to cover the actual obstacle and
drone geometry. Vertical control independently holds absolute altitude with
`clip(3(1-z) - 0.5 vz, -1, 1) m/s`; takeoff further limits climb speed to `0.5 m/s`.

Obstacle names are read from `/poses` and must share the drone state frame.
Stale pose messages or a frame mismatch cause zero commanded XY velocity while
altitude control continues. A fresh message constrains only configured bodies
present in that message: **missing bodies are omitted**, and an empty set allows
goal seeking without obstacle constraints. The code also skips a center exactly
coincident with the drone because its distance gradient is undefined. These
details limit what this demo's avoidance filter can guarantee.

The solver tries CLARABEL, then ECOS, then SCS. An unsolved problem without a
velocity solution returns zero planar velocity. An unhandled solver failure
enters the mission's exception recovery path.

RViz displays `/drone_pose_viz`, `/goal_viz`, `/cbf_obstacles`, and
`/control_velocity_viz`. The last topic draws the commanded XYZ velocity.
At the goal, landing starts automatically. Request it earlier with:

```bash
ros2 service call /cbf/land std_srvs/srv/Trigger '{}'
```

## Body-rate and thrust demos

These demos use offboard outer loops and the onboard rate controller. See the
[advanced guide](body_rate_control.md) for mode setup, units, bounds, the hover
and circle commands, and adding your own controller.

## Landing and stopping

Keep the server running while a mission lands and cleans up. Basic, pattern,
and velocity missions handle Ctrl-C by attempting their per-drone landing
sequence. The CBF mission also exposes `/cbf/land`. Streaming missions release
setpoint priority with `notify_setpoints_stop` before requesting high-level
landing.

Body-rate missions have a separate recovery sequence: stop the legacy stream,
release priority, request onboard landing, and wait for fresh telemetry to
confirm touchdown. Their zero-thrust cleanup then waits for the firmware flying
flag to clear before disarming and restoring the original mode parameters.
Wait for the mission to exit before starting another one. See
[body-rate recovery](body_rate_control.md#flight-checks-and-recovery).

For an immediate per-drone emergency stop:

```bash
ros2 service call /cf3/emergency std_srvs/srv/Empty '{}'
```

Emergency stops cut the motors and can make an airborne drone fall. They are
different from a controlled landing. Firmware locks/crash states may require
a drone reboot before another flight.
