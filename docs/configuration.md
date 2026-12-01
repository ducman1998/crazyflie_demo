# Configuration files

[Back to README](../README.md)

## Robot inventory: `crazyflies.yaml`

Edit [crazyflie_control/config/crazyflies.yaml](../crazyflie_control/config/crazyflies.yaml).
Each `robots` entry connects a ROS/mocap name to a radio URI and robot type:

```yaml
robots:
  cf3:
    enabled: true
    uri: radio://0/80/2M/E7E7E7E703
    initial_position: [0.0, 0.0, 0.0]
    type: cf21
```

`server.launch.py crazyflie_id:=cf3` selects exactly `cf3`, sets it enabled,
and excludes all other inventory entries. It accepts `3` as an alias. An ID
missing from the inventory fails before the server starts. The launch is for
one drone even though several entries have `enabled: true` in the source YAML.

`initial_position` is used when initializing custom rigid-body tracking. It
does not replace measured state or define the takeoff ground height. With
`tracking: vendor`, create the rigid body named `cf3` in the mocap software.

| Setting | Supplied value / meaning |
| --- | --- |
| `robot_types.cf21.motion_capture.tracking` | `vendor`: trust named rigid bodies from the mocap system |
| `robot_types.cf21.motion_capture.marker` | `mocap_deck`: marker geometry for custom tracking |
| `reference_frame` | `mocap`, shared by drone state and obstacle coordinates |
| `stabilizer.estimator` | `2`: Kalman estimator |
| `stabilizer.controller` | `1`: onboard PID controller |
| `commander.enHighLevel` | `1`: enable high-level takeoff, go-to, and landing |
| `locSrv.extPosStdDev`, `extQuatStdDev` | External measurement noise settings; supplied values `0.001` and `0.25` |
| `battery.voltage_warning`, `voltage_critical` | Supplied thresholds `3.8 V`, `3.7 V` |

The server launch forces estimator `2`, controller `1`, and high-level commander
`1` for the selected robot, overriding YAML values. Body-rate missions then
temporarily set their required rate-mode parameters; see the
[controller guide](body_rate_control.md#firmware-mode-and-command-contract).

## Motion capture: `motion_capture.yaml`

Edit [crazyflie_control/config/motion_capture.yaml](../crazyflie_control/config/motion_capture.yaml).
The current setup is:

```yaml
/motion_capture_tracking:
  ros__parameters:
    type: vrpn
    hostname: "192.168.1.141"
    topics:
      frame_id: mocap
      poses:
        send_position_only: false
        qos:
          mode: sensor
          deadline: 100.0
```

This excerpt shows the relevant fields; keep the marker and dynamics sections
from the full file. `deadline: 100.0` is the expected pose frequency in Hz.
Use the same axis orientation, origin, and units for the drone, obstacles, and
mission references; changing a frame name alone does not transform coordinates.

The server launch respects `send_position_only` from the YAML (default `false`),
so external updates can include the measured orientation. It generates
`rigid_bodies` entries only for
robots configured with `tracking: librigidbodytracker`; vendor tracking uses
the vendor's named bodies. See the [tracking package guide](../motion_capture_tracking/README.md)
for the supported backends and tracking modes.

For a swarm with one raw unlabeled OptiTrack marker per drone,
`server_single_marker.launch.py` directly loads `crazyflie_single_marker.yaml` and
`motion_capture_single_marker.yaml`. It starts all robots with `enabled: true`,
selects `librigidbodytracker` and `default_single_marker` for each, and forces
position-only updates. It does not select a `crazyflie_id`. Set each enabled
robot's `initial_position` in `crazyflie_single_marker.yaml` near its own marker in
mocap metres, replacing the zero placeholders with distinct measured positions,
and enable Motive's unlabeled-marker NatNet stream. The marker
offset defaults to zero, so reported XYZ is the marker centre. See the
[single-marker validation steps](../crazyflie_control/README.md#single-marker-swarm-and-estimator-validation).

```bash
# Override the VRPN host without editing the file.
ros2 launch crazyflie_control server.launch.py \
  crazyflie_id:=cf3 motion_capture_host_name:=192.168.1.141

# Use separately maintained YAML files (absolute paths recommended).
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf3 \
  crazyflies_yaml_file:=/absolute/path/crazyflies.yaml \
  motion_capture_yaml_file:=/absolute/path/motion_capture.yaml
```

`mocap:=false` skips starting the mocap node when another process already
publishes `/poses`. Body-rate missions still require a fresh named drone entry
on that topic. Available server backends are `cpp` (default) and `cflib`;
body-rate missions accept only `cpp`. The bundled launch offers no simulator backend.

## State estimates and logging

The server publishes a combined `crazyflie_interfaces/msg/LogDataGeneric`
message on `/cf3/state_estimate`. The values have this exact order:

| Indices | Firmware variables | Wire unit | Decoded unit |
| --- | --- | --- | --- |
| 0–2 | `stateEstimateZ.x`, `.y`, `.z` | mm | m |
| 3–5 | `stabilizer.roll`, `.pitch`, `.yaw` | degrees, firmware pitch convention | degrees; the body-rate wrapper negates pitch |
| 6–8 | `stateEstimateZ.vx`, `.vy`, `.vz` | mm/s | m/s |

The decoder requires exactly nine finite values. It rejects repeated onboard
timestamps so a frozen log cannot refresh the state timeout. The demos do not
need a separate `/cf3/pose` or `/cf3/state_velocity` topic.

The default state rate is `50 Hz`. Supported server rates are
`1, 2, 4, 5, 10, 20, 25, 50, 100 Hz`; these map exactly to the backends' integer
log periods. For a body-rate controller at `100 Hz`, use:

```bash
ros2 launch crazyflie_control server.launch.py \
  crazyflie_id:=cf3 state_log_rate_hz:=100
```

The server forces this state log layout and a `supervisor.info` log at `10 Hz`
in all relevant configuration scopes. It also queries firmware parameter values
on connection. Restart the server to apply logging changes or a rebuilt server.

## Mission settings: `demos.yaml`

[crazyflie_control/config/demos.yaml](../crazyflie_control/config/demos.yaml)
uses one ROS parameter section for each node:

- `takeoff_hover_land`: relative takeoff height, durations, landing height, arming.
- `move_in_pattern`: rectangle size, edge duration, LED ring option.
- `vel_cmd_demo`: absolute XYZ waypoint triples, speed limits, tolerance, turns and timeouts.
- `cbf_node`: target XY position, controller frequency, and obstacle names.

The basic, pattern, velocity, and CBF launches accept `params_file`. Explicit
parameters generated by the launch are applied after the YAML. Consequently,
**even a launch argument's default overrides the same key in the file**.
For example, change `takeoff_height` through a launch argument; change velocity
`waypoints`, which has no launch argument, through a parameter file.

```bash
ros2 launch crazyflie_control vel_cmd_demo.launch.py crazyflie_id:=cf3 \
  params_file:=/absolute/path/my_demos.yaml max_speed:=0.3
```

For all values to come directly from a YAML file, run the node executable:

```bash
ros2 run crazyflie_control vel_cmd_demo --ros-args \
  --params-file /absolute/path/my_demos.yaml -p crazyflie_id:=cf3
```

Body-rate launches have their own arguments and do not read `demos.yaml` or
accept `params_file`. Their default PID gains and limits are in
[body_rate_control.py](../crazyflie_control/crazyflie_control/body_rate_control.py),
with cascade limits in [cascaded_pid.py](../crazyflie_control/crazyflie_control/cascaded_pid.py).
CBF accepts `target_position:="[1.0, -1.0]"` as a launch argument for its absolute
world XY goal in metres. Its default is `[2.4, -2.4]`. Altitude, clearance, and
several gains remain constants in [cbf.py](../crazyflie_control/crazyflie_control/cbf.py).

Launches locate bundled files through the installed package share directory.
After editing source configuration, rebuild `crazyflie_control` and source
`install/setup.bash`, or pass an absolute YAML path to use your file directly.
