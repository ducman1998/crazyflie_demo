# crazyflie_control (ROS 2 Humble)

ROS 2 flight demos and controllers. In the body-rate demos, Python closes position,
velocity, and attitude loops and publishes rate requests plus raw thrust to
the existing Crazyswarm2 server. The demo rises 1 m relative to its measured
starting position, holds XY/yaw for 3 s, and lands. It controls one selected CF.

## Build and run

From `/home/johnvo/workspace/Crazyflie/ros2_ws`:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select crazyflie_server_cpp crazyflie_control
source install/setup.bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf3
```

The C++ server resets each drone's previous logging configuration before setup.
It waits up to one second for a matching reset reply and tries at most three
times. Old log data received during this exchange is discarded with a summary
instead of repeated `Received unrequested data for block` warnings. Missing
replies or firmware rejection stop startup with the drone name and radio URI.
Logging replies are matched to their command and block ID so a delayed reply
cannot acknowledge a different logging operation. This bounded retry applies to
the startup logging reset; other startup exchanges retain their existing waits.

In a second terminal, source the same workspace and inspect the estimator:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch crazyflie_control state_estimate_monitor.launch.py crazyflie_id:=cf3
```

Stop the monitor, then run the takeoff/hover/land mission. The mission checks
preflight automatically before arming:

```bash
ros2 launch crazyflie_control body_rate_hover_simple.launch.py crazyflie_id:=cf3
```

`crazyflie_id:=3` is also accepted. Pass the same ID to the server and demo.
The server enables exactly that inventory entry, even if `enabled: false` in
the YAML. An unknown ID fails before starting the server. These commands
start separate server and controller processes so stopping the controller
leaves the server available for its fallback landing.

Radio URIs and tracking configuration come from `config/crazyflies.yaml` and
`config/motion_capture.yaml`, based on this workspace (VRPN host
`192.168.1.141`, frame `mocap`). Examples:

```bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf1 motion_capture_host_name:=192.168.1.141
ros2 launch crazyflie_control body_rate_hover_simple.launch.py crazyflie_id:=cf1 takeoff_height:=0.5 hover_duration:=5.0
```

The body-rate demos require the C++ server backend. The server also supports
`backend:=cflib` for the other flight demos. `control_rate_hz:=100.0` changes
body-rate command frequency. Set the combined estimator
logging frequency separately on the server, for example:

```bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf3 state_log_rate_hz:=100
```

`state_log_rate_hz` defaults to 50 Hz and applies to position, attitude, and
velocity together on `/cf3/state_estimate`. Supported rates are 1, 2, 4, 5, 10,
20, 25, 50, and 100 Hz; other values are rejected to avoid backend period
truncation. For body-rate flight, use 50 or 100 Hz to match the controller rate.
The Crazyswarm2 simulator does not implement this
legacy command path and is not offered as a backend here.

The body-rate mocap guard checks the named `/poses` entry against onboard
position, in addition to estimator freshness and flight limits. These demos
always require mocap. `mocap:=false` on the server launch skips starting the
mocap node when a separate process already publishes `/poses`.

## Single-marker swarm and estimator validation

For a swarm with one raw unlabeled OptiTrack marker per drone, use
`server_single_marker.launch.py`. This standalone launch loads
`config/crazyflie_single_marker.yaml` and `config/motion_capture_single_marker.yaml`
and starts every robot with `enabled: true`. It generates one `rigid_bodies`
entry per enabled robot and uses `librigidbodytracker` with
`default_single_marker`. Choose the swarm by editing the YAML `enabled` flags;
this launch has no `crazyflie_id` argument. The normal `server.launch.py`
still selects one robot and defaults to named VRPN bodies with orientation.

In Motive, enable NatNet streaming with Multicast, Unlabeled Markers, Rigid
Bodies, and Z-up axes (default command/data ports 1510/1511). Disable each drone's
rigid-body asset so its marker is streamed as unlabeled. Set every enabled robot's
`initial_position` in `config/crazyflie_single_marker.yaml` near its own marker's
starting position in mocap metres; this associates markers with robot names.
The supplied zero positions are placeholders: replace them with distinct measured
positions before using the swarm.
Set NatNet's Local Interface to the mocap PC's network address
(`192.168.1.141` in this setup), and allow NatNet UDP traffic through its firewall.
The loopback interface only serves clients on the mocap PC. See the
[Motive streaming settings](https://docs.optitrack.com/motive-ui-panes/settings/settings-streaming).

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select crazyflie_control
source install/setup.bash
ros2 launch crazyflie_control server_single_marker.launch.py
```

In another terminal with the same workspace sourced:

```bash
ros2 launch crazyflie_control state_estimate_monitor.launch.py crazyflie_id:=cf11
# Optional: inspect raw points and the tracked marker sent to the server.
ros2 topic echo /pointCloud --once
ros2 topic echo /poses --once --qos-reliability best_effort
```

Move the drone by hand: estimated XYZ should follow the marker, and estimated
velocity should return near zero when stationary. `/poses` orientation is NaN,
which makes both server backends send external position only. The onboard
Kalman estimator still reports attitude, but one marker provides no external
yaw reference, so yaw can drift. No flight mission is started by this launch.

If the mocap node only prints `Be about to connect mocap system.` and never
`Connected to mocap system.`, it has not completed the NatNet connection.
An absent `/poses` topic at this stage is a connection problem; estimator logs
alone do not confirm that external positions reach the drone. Check NatNet's
Enable setting, Local Interface, command port 1510, and firewall before adjusting
estimator parameters. VRPN streaming is a separate setting and does not supply
this raw-marker connection. The single-marker inventory also sets
`motion_capture.enabled: true` because the C++ backend uses that legacy flag to
warn when no mocap messages arrive.

The default zero marker offset reports the marker centre. Adjust
`default_single_marker.offset` in `motion_capture_single_marker.yaml` for a measured
marker-to-drone correction; without marker attitude, that correction is fixed
in mocap axes. `motion_capture_host_name`, `state_log_rate_hz`, `backend`, `mocap`,
`crazyflies_yaml_file`, and `motion_capture_yaml_file` are available on
`server_single_marker.launch.py`. The logging rate applies to every enabled drone.

With the C++ backend, both server launches also cap mocap radio forwarding at
`state_log_rate_hz`. At 50 Hz, the server sends the newest received `/poses` frame
every 20 ms, discarding intermediate frames. A frame is forwarded only once;
if mocap stops, the server does not replay the last measurement. The ROS `/poses`
topic itself keeps its original rate. `forward_mocap:=false` still disables
forwarding entirely. Startup reports the forwarding cap. Other launch files can
set the C++ parameter `mocap_forward_rate_hz` (default 0 means uncapped).

The C++ server routes each physical drone's external position/pose only to its
own radio/channel/data-rate broadcast connection. Tracked objects configured
with `connection: none` still go to every radio. For 19 position-only drones
distributed as 5/5/5/4, this produces seven packed mocap packets per frame instead
of twenty (175 instead of 500 packets/s at 25 Hz). Physical drones' peer positions
are no longer broadcast to other radio groups.

World-velocity commands use a ROS subscription depth of one and replace older
unsent commands of the same type in the C++ link queue. There can be one pending
world-velocity command plus an already-transmitted packet awaiting a SafeLink
acknowledgement. Such retries keep their original payload and sequence bits.
Individual stop, arm, and flight-mode commands discard pending replaceable
setpoints, while preserving ordinary requests and reliable-link retries.
Ordinary request queues do not have a new size limit or expiry policy.

Each radio scheduling pass serves at most two broadcast packets followed by up
to eight individual connections, one packet or poll per connection. Both groups
rotate between connections. A continuously busy broadcast queue therefore
cannot exclude individual commands/polls, and a drone retry cannot exclude the
other drones. These bounds count transmission attempts; USB delays and radio
retries can still delay delivery. Restart the C++ server after rebuilding to use
these changes; drone firmware does not need to be flashed.

## Radio connection debug dashboard

For a stationary state-only benchmark, restart the server with:

```bash
ros2 launch crazyflie_control server_single_marker.launch.py \
  minimal_logging:=true mocap:=false forward_mocap:=false state_log_rate_hz:=50 \
  query_all_values_on_connect:=false
```

`minimal_logging` keeps only the combined state log, removes the supervisor
log, and disables the C++ periodic latency probes/watchdog. `mocap:=false` skips
starting the tracking node; `forward_mocap:=false` also prevents the server from
forwarding an existing `/poses` stream to the radios. Both server launches offer
these options, with normal flight behavior preserved by default. Use the defaults
for flight: the swarm mission requires supervisor feedback and mocap.

For faster C++ startup, `query_all_values_on_connect:=false` skips reading every
firmware parameter value. The parameter TOC still loads (normally from its CRC
cache), configured firmware values are still written, and estimator reset still
runs. This reduces startup traffic; it does not change the steady-state log rate.
The default remains `true`: body-rate controllers read additional firmware values
from the server's ROS parameter mirrors. With `false`, unqueried values are unset.

The `/cmd_*` topics are command subscriptions: they do not send radio packets
unless another node publishes commands. `robot_description` is published once.
`/pointCloud` and tracking `/tf` are PC-side visualization; `/poses` is the stream
that the server normally forwards to radios. Removing idle topic names does not
increase radio throughput.

With your swarm server already running:

```bash
ros2 launch crazyflie_control connection_benchmark.launch.py
```

This live Matplotlib dashboard subscribes to `/cfN/state_estimate` for every
**enabled** drone in `crazyflie_single_marker.yaml`. Pass `crazyflies_yaml_file`
if your server uses a different inventory. It displays per-drone received/fresh
Hz, target percentage, packet age, last/maximum gaps and timeout counts, plus per-radio total Hz,
slowest drone, health counts, and a live history. USB dongles are grouped using
the index in `radio://INDEX/...`.

The default target is 50 Hz. Rates use the **last three fresh samples** (two
arrival intervals), with overdue silence reducing the rate. After `state_timeout`
(default 0.3 s) without a fresh sample the displayed rate is zero. Maximum gap
and timeout-gap counts persist after reception recovers, so a short dropout is
not hidden by the next three good samples. Match the server's log rate using
`state_log_rate_hz:=25`, for example. Repeated onboard timestamps, malformed
states and packets older than `state_timeout` do not count as fresh. Green
requires three fresh samples, at least 90% of target, and no timeout in those
intervals. These are received ROS state rates, not RF packet counts.

By default the benchmark also sends **zero world-velocity commands at 50 Hz per
drone**, matching the mission's command interface and adding command traffic to
the existing server. `command_rate_hz` sets this load independently of the state
log rate. Commands start only when fresh supervisor feedback confirms **every
enabled drone is disarmed and not flying**. Use server `minimal_logging:=false`
for that feedback. If firmware auto-arms at boot, disarm the drones before the
bench; the default mode does not arm/disarm them. The dashboard shows whether load is
active or paused. Exiting stops the stream and requests a setpoint-priority
handoff for disarmed drones that received commands.

For an **armed bench test with propellers physically removed**, use:

```bash
ros2 launch crazyflie_control connection_benchmark.launch.py arm_drones:=true props_removed:=true command_rate_hz:=50.0
```

This mode waits for fresh state/supervisor feedback, rejects an already-flying
drone, releases setpoint priority, sends batched arm requests, and waits for
fresh `ARMED` and `CAN_FLY` flags from every drone before streaming zero world
velocity. It sends no takeoff or trajectory commands. **Zero velocity still
produces motor thrust**: the firmware velocity controller adds hover thrust
even when `vz=0`. `props_removed:=true` is a user confirmation, not a sensor
check; arming is refused unless it is provided. Supervisor faults or lost
supervisor feedback stop the armed run. Esc/close/Ctrl-C/SIGTERM stops velocity
traffic, sends zero-thrust commands until firmware confirms motors stopped,
then disarms every requested drone and verifies fresh feedback. ROS remains
active during cleanup. `arm_timeout` (default 5 s) bounds each service/feedback
wait. The default `arm_drones:=false` keeps the disarmed traffic behavior above.

**When monitoring an actual flight, use `send_zero_velocity:=false`** so the
benchmark remains passive. Zero velocity is an active control request on an
armed drone. Do not arm drones while running the stationary load mode.

Use `gui:=false` for terminal output. `sample_count` (default 3) and `refresh_hz`
(default 5) control the sample count and display refresh. Press ESC with the
chart focused, close the window, or press Ctrl+C to exit. The tool attaches to
the existing server and does not reconfigure it or save data.

## Swarm takeoff and landing

`swarm_takeoff_land.launch.py` flies every enabled drone from the same
`crazyflie_single_marker.yaml` inventory as the swarm server. Assign distinct
measured `initial_position` values first. The mission sorts names numerically
(`cf2` before `cf10`), checks the
whole swarm while displaying live positions in RViz, then waits for Enter before
arming any drone. After every drone confirms
it is armed and ready, the mission streams `/cfN/cmd_velocity_world` commands
at the configured rate (currently 50 Hz). Each drone holds its measured starting
XY and onboard yaw while following a minimum-jerk ascent to its assigned
**absolute Z layer** in the configured `frame_id`. By default, the layers are
**0.50, 0.65 and 0.80 m**: `takeoff_height` is the lowest layer, with
`altitude_layer_spacing` between layers. The assignment uses configured initial
XY positions to favor different layers for close neighbors, independently of
radio groups. One drone uses one layer; two drones use two. Layers remain fixed
during hover and rotation. Both swarm launches accept `altitude_layers` from 1 to 5,
limited to the enabled drone count, and `altitude_layer_spacing:=0.15`;
use `altitude_layers:=1` for a common height.
Assignments are printed before arming. Altitude separation may reduce airflow
interaction, but is not a substitute for horizontal spacing.
Mocap position error,
reference velocity, a bounded height-error integral, and damping from the onboard
velocity estimate determine each drone's velocity command. The integral corrects
small persistent vertical tracking offsets, is limited to 0.10 m/s, and stops
accumulating into a saturated vertical speed command. It remains active through
hover and descent. Commanded speed and yaw-rate limits are configured in
`config/swarm_takeoff_land.yaml`. Feedback remains active during hover to correct
position drift.

The ascent reference advances on elapsed time alone and reaches each layer after the
configured `takeoff_duration` (3 seconds). Each drone receives its own velocity
correction from its own position and velocity feedback. A lagging drone or a
large height spread cannot slow or pause the other drones' climb reference.
After the reference finishes, each drone continues correcting toward its assigned
height. Drones already there hold position while the others finish climbing.
The final settling check must pass within `phase_timeout`, otherwise the mission
requests recovery landings for the active drones.
The 2-second hover begins only after both onboard estimates and mocap positions
are within 3 cm of the height target, XY errors are within 5 cm, speeds are below
0.10 m/s, and the spread of height errors relative to assigned layers is at most 4 cm.

All drones then follow a shared descent fraction toward their individual
**measured ground heights**, nominally 3 seconds. Like ascent, the descent
reference advances on elapsed time without slowing or pausing for tracking error.
Each drone corrects its own motion with feedback. Within `landing_approach_height`
(20 cm) of measured ground, a smooth blend fades position tracking into a downward
`landing_speed` (0.08 m/s). The height integral is preserved, and
`landing_velocity_ki` adds bounded velocity-error correction near ground so a small
tracking bias does not leave the drone hovering above the floor. Integral updates
freeze at stationary contact to avoid accumulating against the ground.
A braking-distance speed envelope eases the approach, while
`landing_max_acceleration` (0.40 m/s²) limits changes in the vertical velocity
command throughout descent. These limits can extend the actual landing beyond
the nominal reference duration. XY and yaw feedback remain active until both
estimator and mocap report clearance at or below `landing_stop_height` (5 cm)
above that drone's measured ground. At that point its velocity stream stops and
zero-thrust commands begin immediately, letting it settle the final few centimetres.
This cutoff is independent for each drone; other drones keep descending normally.
Once stopped, a drone's velocity stream stays off even if the measured height
rises again. Normal landing does not call the land service.
Touchdown requires both estimator and mocap heights to be within
`landing_touchdown_tolerance` (8 mm) above measured ground (or `height_tolerance`
if smaller), and estimated speed below
both `stationary_speed` and half `landing_speed`, continuously for 0.2 seconds.
This prevents a slow descent from counting as stationary contact. Exceeding
`descent_duration + phase_timeout` without confirmed touchdown triggers recovery.
The 5 cm cutoff is not touchdown confirmation. Once every drone has actually
touched down, zero-thrust commands continue until firmware confirms motors
stopped, then the mission disarms the drones.
The motor-stop confirmation takes at least 2.2 seconds with zero thrust already
being sent; this is a firmware feedback wait after touchdown. The log marks each
drone's velocity cutoff. Ctrl-C after cutoff continues zero thrust and waits for
touchdown before disarming that drone, without restarting its onboard landing.
All velocity commands and services target only enabled inventory entries.
There is no `/all/land` broadcast, which would also reach other drones on the
server's broadcast channels.

The ROS position-feedback loop drives each drone's onboard world-velocity
controller. Shared timing coordinates ascent and descent across altitude layers;
physical tracking still depends on estimator accuracy, controller tuning, and
ground effect. The mission
checks measured height and spread before advancing rather than assuming perfect
synchronization. A timeout reports the individual height, XY, speed, and spread
errors and each drone's last vertical command and integral correction. During
flight, a once-per-second status log shows reference height, trajectory progress,
pace, height lag/spread, and per-drone measured height, clearance above measured
ground, measured vertical velocity,
commanded vertical velocity, and integral correction.
Preflight requires `takeoff_height` to exceed every measured ground height by
more than `landing_approach_height`. `landing_speed` must not exceed
`max_vertical_speed`. `land_height` and `land_duration` apply only to the onboard
landing service used during fault or interruption recovery.

`mocap_timeout` allows tracked-marker `/poses` entries to be up to 0.6 seconds
old before aborting. Onboard state freshness remains independently limited by
`state_timeout` (0.3 seconds). `mocap_tolerance` is the separate position
disagreement limit between the tracker and onboard estimator (0.15 m).
Both swarm missions share one `/poses` subscription and cache, with separate
per-drone freshness checks; a missing name never refreshes that drone's position.

Build after editing the inventory or mission settings:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select crazyflie_control
source install/setup.bash
ros2 launch crazyflie_control server_single_marker.launch.py
```

In a second terminal, open the live RViz preview:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch crazyflie_control swarm_takeoff_land.launch.py
```

Both hardware server backends automatically reset each enabled physical drone's
Kalman estimator on startup, after applying firmware parameters and before
starting telemetry. The server pulses `kalman.resetEstimation` to `1`, waits
0.1 seconds, then writes `0`. Disabled drones and virtual objects are excluded.
This is enabled by default for every launch using these servers; the ROS parameter
`firmware_params.reset_estimator_on_connect` can explicitly disable it if needed.
Restart the server to reset the estimators. Starting a mission does not reset
them again or require the server's parameter-write service. Preflight checks that
the estimates have settled. After all drones pass, the terminal prompts you to
inspect the positions and ID/color groups in RViz, then press **Enter in the
terminal running this launch** to start the flight sequence. The preview and
readiness checks keep updating while waiting; no arming or flight commands are
sent. The Enter wait has no time limit. If a drone loses readiness while waiting,
temporary firmware readiness changes or an incomplete stationarity window pause
takeoff. The mission requires fresh ready flags and a complete stable rolling
window; valid position history continues updating through a temporary firmware
pause. Actual sample gaps reset that window. Enter presses during the pause are
discarded. Press Enter again
after the ready message. A continuous readiness pause is limited by
`preflight_timeout` (45 seconds by default). Explicit firmware faults, stale
telemetry, excessive tilt, movement or position errors still abort without arming.
Pressing Enter rechecks current readiness before takeoff. Ctrl-C cancels without
starting flight. Run this launch from an
interactive terminal so it can read the keyboard.

After landing and disarming, RViz stays open with a colored trajectory trail for
each drone. Press **Esc in the launch terminal** (no Enter needed) to save the
experiment and close this mission launch and its RViz window. The separate server
continues running. Esc is read after flight completes; Ctrl-C during flight still
uses the existing landing recovery and saves any recorded data afterward.

Each run saves into `./experiments/<UTC timestamp>_<unique ID>/`, relative to the
directory where you launch the mission. Override this with
`experiment_directory:=/absolute/path/to/experiments`. The terminal prints the
full output path. Files are:

- `telemetry.csv`: distinct estimator samples at up to `control_rate_hz`, with
  elapsed/ROS timestamps, drone ID, phase, XYZ, velocity, attitude, latest fresh
  mocap position, reference/commanded vertical motion, and supervisor flags.
- `overview.png`: XY/XZ trajectory projections and altitude over time for each drone.
- `experiment.yaml`: inventory, parameter settings, measured ground heights,
  completion status, final drone state, and sample counts.

Recording begins after Enter and ends after flight/recovery cleanup. Trails stay
visible while waiting for Esc. Stale, repeated, or wrong-frame estimates are
excluded. RViz shows only the latest 200 trajectory points per drone (about four
seconds at 50 Hz); CSV and exported plots retain the full recording. Both swarm
launch files run marker and TF publishing at 10 Hz in a separate
`swarm_visualization` process, outside the flight controller's executor and Python
GIL. `/swarm/recording` starts and freezes its bounded trails with the mission.
CSV/settings are still saved if plotting fails. The `swarm_trajectories` namespace
in RViz toggles the trails.

The server must publish state estimates, supervisor feedback, and fresh named
`/poses` entries for every enabled drone. Preflight requires a 3-second window
with at least 20 distinct samples per drone, within 15 cm of its configured
initial position, no more than 4 cm of position spread and 2 cm of drift between
the two halves of the window, and estimated speed below 0.10 m/s. It also checks
onboard/mocap agreement, firmware readiness, and per-drone service availability.
A stable estimate at the wrong location fails. Frozen/stale telemetry cannot
fill the window. Any drone failing these checks blocks takeoff of the entire
swarm; preflight times out after 45 seconds without arming.

Both swarm launches accept `control_rate_hz:=15` to override the velocity command
rate. Any finite positive value is accepted, including fractional Hz; zero,
negative, nonfinite, and nonnumeric values fail launch explicitly.
Omitting the argument preserves the rate from `params_file` (50 Hz in the supplied
configuration). Startup prints the effective command rate. The host command-gap
watchdog allows three configured command periods with a 150 ms minimum; firmware
watchdogs remain independent, so accepting a low rate does not disable their
setpoint timeouts. State logging and mocap forwarding rates are configured
separately on the server.

Combined state packets with nonfinite fields, angles outside +/-180 degrees
(with a small rounding margin), or position/velocity outside the signed int16
wire range are discarded before updating control or visualization. A throttled
warning reports discarded samples. Control keeps the last valid sample
until its existing freshness timeout; rejected packets never refresh that age.
Ordinary excessive tilt (for example 35 degrees) still triggers the mission's
30-degree attitude check. This filter does not smooth data or change flight limits.

Adjust these thresholds and flight durations in
`config/swarm_takeoff_land.yaml`, or supply `params_file:=/absolute/path/mission.yaml`.
For a separate inventory, pass the same
`crazyflies_yaml_file:=/absolute/path/inventory.yaml` to both launches. Set
`frame_id` on the mission launch to the server's estimator/mocap frame if it is
different from `mocap`. `rviz:=false` runs the mission without opening RViz.

RViz subscribes to `/swarm/positions`: measured position spheres and drone ID
labels share a color for each USB dongle index (`radio://0/...` is blue,
`radio://1/...` orange, `radio://2/...` green). Compact labels use `ID-RadioID`,
for example `cf1-0`.
RViz's **Drone TF frames** display draws each drone's body axes: X red, Y green,
and Z blue. The mission broadcasts `frame_id -> cfN` transforms at 10 Hz from
the existing combined estimator samples; the server resets before starting those samples. This
adds no firmware log blocks or radio traffic. Firmware pitch is converted to
the standard right-handed convention. Missing, stale, or mismatched-frame
estimates stop that drone's TF updates; RViz fades the axes out within one second.
The supplied server configuration disables its separate pose/TF log; keep that
disabled when using the mission's broadcaster so each `cfN` TF has one publisher.
The TF display's **Frames** list also lets you hide the separate `cfN_mocap`
frames provided by the mocap node; single-marker mocap does not measure attitude.
Missing estimates show waiting labels; stale estimates turn gray. Position
updates continue after the mission finishes until the launch is stopped.
The global origin is labelled with the frame name and `(0,0,0)`. One-metre
arrows mark positive X (red), Y (green), and Z (blue), with matching axis labels.
These use the same `frame_id` as the drone positions, including when it is
overridden on the launch command.

During flight the mission continues checking every drone. A stalled velocity
stream, failed check, or Ctrl-C stops the stream, releases command priority, and
requests onboard landings for airborne drones that have not reached their
near-ground cutoff. Drones already cut off keep receiving zero thrust. Disarming
requires confirmed touchdown and motor-stop feedback. Keep the separate server
terminal running during this cleanup. Normal descent uses velocity control until
each drone reaches 5 cm clearance, then zero thrust for final contact. Recovery
requests all necessary landings before waiting for cleanup. Flight starts after
successful preflight checks and Enter.

## Rotate the swarm formation and land in place

With the normal swarm server running (`minimal_logging:=false`,
`forward_mocap:=true`), launch:

```bash
ros2 launch crazyflie_control swarm_rotate_land.launch.py
```

This reuses the takeoff/landing configuration, preflight checks, Enter gate,
velocity controller, RViz trails, experiment recording and interruption recovery.
The rotation mission uses `/cf*/state_estimate` for position feedback and checks,
with no `/poses` subscription. Its telemetry leaves the mocap columns empty.
Estimator freshness, attitude, flight-envelope and supervisor checks remain active.
Keep the server's `forward_mocap:=true` so external positions still reach the
onboard estimators.
After all drones settle at their assigned altitude layers, it measures the XY centroid from
state estimates and rotates the complete formation counterclockwise around that fixed
center twice. All drones share one angle, preserving the formation's nominal
spacing, while holding altitude and their original individual yaw. The angular
profile uses smooth speed ramps with steady angular speed between them. At the
end, each drone's current estimated XY becomes its landing hold position and descent
starts immediately. There is no return-to-start maneuver, precise alignment
wait, or final hover after rotation.

World-velocity yaw commands use degrees/s, with positive rates increasing the
estimator yaw angle. The C++ packet encoder compensates for the firmware's
inverted legacy velocity-packet yaw convention, matching cflib. After updating
this encoder, rebuild `crazyflie_server_cpp` and restart the separate server;
relaunching only the mission does not replace a running server binary.

Defaults are `rotation_rounds:=2`, `rotation_period:=5.0` seconds per round,
`rotation_ramp_duration:=1.0`, `max_horizontal_speed:=2.0` m/s,
and `max_rotation_acceleration:=3.0` m/s².
For example, `rotation_period:=4.0` requests two rounds in eight seconds.
`rotation_duration` can override the total requested time (default 0 uses the
period). The duration increases if needed to keep the outer reference speed
below 80% of the command speed limit and its acceleration below the specified
limit. Consequently large formations may take longer than the requested period.
The center, radius and actual seconds per round are printed after takeoff.
The higher speed limit applies only to this launch; the original takeoff/landing
launch retains its existing settings. Allow room for the full circular sweep of
the formation. The original horizontal tracking tolerance follows each rotating
reference; the existing altitude, feedback and firmware checks remain active.

## Simplified body-rate demo

The hover launch exposes the drone ID, takeoff height,
hover duration, and controller rate. Start the C++ server in one terminal,
then the mission in another terminal with the same workspace sourced:

```bash
ros2 launch crazyflie_control server.launch.py crazyflie_id:=cf4
ros2 launch crazyflie_control body_rate_hover_simple.launch.py crazyflie_id:=cf4 takeoff_height:=0.5 hover_duration:=3.0
```

Launching the simplified mission automatically checks state/mocap, configures
rate mode, arms, takes off, hovers, and lands. It reads `posCtlPid.thrustBase`
and `thrustMin` from the drone. PID gains are defined by `default_pid_parameters()` in
`body_rate_control.py`, based on the local CF2 firmware; they are not queried
from the drone. Takeoff and landing durations default to 4 seconds. Safety
limits are fixed in the base class. The hover launch keeps `hover_duration`,
mapping it to the base class's `tracking_duration` parameter.
`control_rate_hz` defaults to 50 Hz and accepts 50–100 Hz. For example, append
`control_rate_hz:=100.0` to the mission launch. To receive fresh state at the
same rate, also pass `state_log_rate_hz:=100` to the server launch.

The default hover holds the requested altitude above startup ground, using the
measured XY position and yaw after takeoff. The default PID carries its integral
and derivative history from takeoff into tracking and back into landing, while
keeping separate controller objects. This preserves the thrust trim needed to
support the drone when switching phases. Custom tracking controllers keep their
own initialization and state.

The server also publishes `supervisor.info` on `/cfN/supervisor` at 1 Hz by default.
Preflight rejects locked, crashed, or otherwise unavailable firmware, and arming
must be confirmed by fresh onboard feedback before nonzero thrust is sent.
After touchdown, the mission keeps sending zero thrust for at least 2.2 seconds
and waits for firmware to clear its flying flag before disarming. This prevents
auto-arming firmware from re-entering its flying state and watchdog-locking
after the command stream ends. Wait for the mission to exit before relaunching it.
Restart the server after rebuilding to enable the supervisor topic. A drone that
is already locked still needs one reboot; the updated cleanup prevents this
particular lock on subsequent flights.

## Adding trajectories and controllers

The reusable `BodyRateFlight` class in `body_rate_flight.py` owns the flight
loop, checks, command sending, and PID takeoff/landing. Its `run()` is:

```python
with self._flight():
    self.takeoff()
    self.follow_trajectory(self.trajectory, self.tracking_duration)
    self.land()
```

`BodyRateHoverDemo` is a short subclass using the default stationary trajectory.
`CircleDemo` in `body_rate_circle_demo.py` overrides both `trajectory(t)` and
`create_tracking_controller()` to show where to select a trajectory generator
and controller. It reuses the existing `circle_reference()` and `PIDController`;
replace either in those methods for your experiment. Keep the inherited `move()`
unless you need extra logic per control step. Takeoff and landing use their own
base PID. Its circle passes through the measured
tracking start position and returns there, with zero reference speed and
acceleration at both ends. Yaw and altitude stay fixed. With the server running:

```bash
ros2 launch crazyflie_control body_rate_circle_demo.launch.py crazyflie_id:=cf4 takeoff_height:=0.5 circle_radius:=0.2 tracking_duration:=10.0 control_rate_hz:=50.0
```

`circle_radius` accepts finite positive radii, including 1 m and larger. Since
the circle starts at its edge, the farthest point is two radii from the start.
The circle's horizontal flight boundary therefore scales to
`2 * circle_radius + 0.75` metres from the takeoff point. The extra 0.75 m
allows for takeoff drift and tracking error. Both measured state and generated
references must stay inside this boundary. The hover demo keeps its 0.75 m
boundary. Landing holds the measured end position and yaw while descending.

Increase `tracking_duration` in proportion to the radius to maintain similar
speed. For example, a 1 m circle over 20 seconds:

```bash
ros2 launch crazyflie_control body_rate_circle_demo.launch.py crazyflie_id:=3 circle_radius:=1.0 tracking_duration:=20.0
```

A new experiment extends `BodyRateFlight` or `CircleDemo` with two hooks:

- `trajectory(t) -> Reference`: generate a reference at elapsed time `t` in
  seconds. `self.tracking_start_position` and `self.tracking_start_yaw_deg`
  are captured once after takeoff.
- `create_tracking_controller()`: construct a controller with `compute()`.
  This factory runs after thrust calibration is read, before arming, so a DL
  model can load here. The default constructs a tracking PID.

`Reference` carries world-frame `position` (m), `velocity` (m/s),
`acceleration` (m/s²), and `yaw_deg`. Velocity and acceleration default to zero.
The default PID uses position/yaw; replacement controllers can use every field.
The ROS-independent generators in `body_rate_trajectories.py` also work offline.

The controller interface is:

```python
def compute(self, current_position, current_orientation,
            current_linear_velocity, current_angular_velocity, reference, dt):
    # Return BodyRateCommand(roll_rate_deg_s, pitch_rate_deg_s, yaw_rate_deg_s, thrust_pwm).
    ...
```

The four measured inputs are three-element arrays: world position (m),
roll/pitch/yaw (degrees), world velocity (m/s), and estimated body angular
velocity `[p, q, r]` (degrees/s). `dt` is the control interval in seconds.
Body axes are x forward, y left, z up, with right-handed rotations.
Angular velocity is estimated from received attitudes rather than gyro telemetry.
`move()` forwards these inputs and the reference to the selected controller;
you can keep it unchanged when adding a model. Return `BodyRateCommand` in the
same body frame. Sign conversion and output bounds are handled internally.
Takeoff and landing always use their own PID controller.

These demos always require mocap, supervisor feedback, and the C++ backend.
Firmware parameter writes are checked for service acceptance. Interruption
handling still hands off to onboard landing, and cleanup waits for firmware
to clear its flying flag after confirmed touchdown, then disarms/restores modes.

## Other flight demos

With `server.launch.py` running, choose one mission in a second terminal:

```bash
# Renamed from hello_world: take off, hold the measured position/yaw, and land.
ros2 launch crazyflie_control takeoff_hover_land.launch.py crazyflie_id:=cf3

# Fly four rectangle edges, move to the center, and land.
ros2 launch crazyflie_control move_in_pattern.launch.py crazyflie_id:=cf3
# Without an LED-ring deck, append use_led_ring:=false.

# Fly the original world-frame waypoints and turn 90 degrees at each one.
ros2 launch crazyflie_control vel_cmd_demo.launch.py crazyflie_id:=cf3

# Velocity-controlled climb, planar CBF avoidance, altitude hold, then land.
ros2 launch crazyflie_control cbf_rviz.launch.py crazyflie_id:=cf3 rviz:=false target_position:="[1.0, -1.0]"
# Same mission with the packaged RViz displays:
ros2 launch crazyflie_control cbf_rviz.launch.py crazyflie_id:=cf3
```

Every launch accepts `crazyflie_id:=cf3` or `crazyflie_id:=3`. The renamed
`takeoff_hover_land`, `move_in_pattern`, and `vel_cmd_demo` use per-drone
services and the combined `/cfX/state_estimate` topic for feedback, including
measured velocity for the waypoint PD controller. They do not need `/cfX/pose`.
Their takeoff heights are relative to the initial ground estimate. Velocity
demo waypoints remain absolute world coordinates from the original script.
Mission settings are in the bundled `config/demos.yaml`; pass `params_file`
to use another file. Matching launch arguments override file values.

CBF defaults to goal `[2.4, -2.4]` m and absolute takeoff altitude of 1 m.
Choose an absolute mocap/world XY target with `target_position:="[1.0, -1.0]"`;
changing the target requires no source edit or rebuild. Its named obstacles
are read from `/poses` in the same frame as
`state_estimate`. Configure their names with, for example,
`obstacle_names:="[box1, box2]"`. Request landing with:

```bash
ros2 service call /cbf/land std_srvs/srv/Trigger '{}'
```

The package includes its own robot and mocap YAMLs and RViz file; none of the
launches depend on `crazyflie_test`. CBF uses `crazyflie_py` and `cvxpy`.

## Rate and thrust contract

The controller publishes `geometry_msgs/msg/Twist` on
`/cfN/cmd_vel_legacy`. **This topic does not carry SI velocity commands.**
For a desired rate in the controller's standard body frame (x forward,
y left, z up):

| Twist field | Value | Unit |
| --- | --- | --- |
| `linear.x` | pitch rate | deg/s |
| `linear.y` | roll rate | deg/s |
| `linear.z` | thrust | raw PWM, 0 to 60000 |
| `angular.z` | negative yaw-rate request | deg/s |

The C++ server maps roll from `linear.y`, pitch from negative `linear.x`, and
yaw from `angular.z`. The firmware RPYT decoder negates packet yaw. Firmware
`stabilizer.pitch` uses the inverted pitch convention; the body-rate wrapper
converts it to standard pitch before calling a tracking controller.

Before flight, the node sets and checks `stabilizer.controller=1`, disables
`flightmode.althold/poshold/posSet`, and sets
`flightmode.stabModeRoll/Pitch/Yaw=0`, as described in the
[Bitcraze parameter reference](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/params/).
It arms via `/cfN/arm` and sends a zero-thrust unlock stream.
Parameter-setting failures stop the mission.
The controller checks the server's `control_backend` identity before setup;
a backend/sign mismatch fails before arming. The C++ server forwards firmware
parameter writes within the parameter service callback, rather than relying
on an asynchronous parameter-event subscription. This acknowledges forwarding,
not firmware execution. The controller confirms firmware readiness and arming
through `/cfN/supervisor` before sending any nonzero thrust.
Original mode parameters are restored after confirmed touchdown and disarming.

**Firmware yaw limitation:** the local `controller_pid.c` directly replaces
roll/pitch rate setpoints, but integrates yaw rate into a yaw-angle target and
runs its onboard yaw-attitude PID. Thus this implements direct roll/pitch
rates plus the firmware's yaw-rate request and raw thrust. Three fully direct
body-rate axes would also require a firmware controller change. No firmware
files are modified by this package.

## State and failure handling

The body-rate controller, state monitor, and flight demos use the combined
`/cfN/state_estimate` log. The supplied server launch enables it at
50 Hz by default (`state_log_rate_hz` overrides it), with variables in this exact order:

```text
stateEstimateZ.x, stateEstimateZ.y, stateEstimateZ.z,
stabilizer.roll, stabilizer.pitch, stabilizer.yaw,
stateEstimateZ.vx, stateEstimateZ.vy, stateEstimateZ.vz
```

Indices 0–2 are position in mm, indices 3–5 are roll/pitch/yaw in degrees,
and indices 6–8 are velocity in mm/s. Position and velocity are converted to
metres and m/s. Six int16 and three float32 values fit one CRTP log packet. The reader
rejects malformed/nonfinite samples and repeated timestamps do not refresh
its timeout. It does not rely on `stateEstimateZ.quat`, which was unusable in
the ROS 1 setup. This order matches the existing `crazyflie_test` config.
The previous `/state_velocity` topic/order is no longer used.

The server also logs `supervisor.info` on `/cfN/supervisor` at 1 Hz. Missing
or unhealthy supervisor feedback cancels preflight. Fresh armed/can-fly feedback
is required after the arming request. Restart the server after rebuilding to
apply changes to its log configuration.

Both server launches accept `supervisor_log_rate_hz` (1, 2, 5 or 10 Hz, default 1).
Keep `minimal_logging:=false` for missions. Supervisor readers use a 3.0 s
freshness timeout by default, allowing normal 1 s publication intervals and
some dropped packets. Both swarm mission launches expose `supervisor_timeout`,
also defaulting to 3.0 s. Other controllers can set the same ROS
parameter. State/mocap freshness limits remain separate. Lower supervisor rates
reduce radio traffic but delay firmware fault-state updates. A timeout now
reports the actual feedback age instead of suggesting a server rebuild.

The server queries firmware parameter values on connect so thrust calibration
is available. If running your own server, supply that setting and the exact
combined state and supervisor logging blocks. The body-rate controller uses neither a
`crazyflie_py` API object nor a TF lookup.

Preflight requires a stable, fresh state for 1 s. During flight the node checks
state/mocap freshness, tilt, speed, XY radius, altitude, and loop stalls. PIDs
bound rates, tilt, thrust, and integral accumulation. This remains a controller
that needs flight tuning; software checks do not establish hardware stability.

On a control failure or Ctrl-C, the node stops its legacy stream, calls
`notify_setpoints_stop`, requests an onboard landing to startup ground + 4 cm,
then sends zero thrust only if fresh position and velocity confirm touchdown.
The zero-thrust stream continues until firmware clears its flying flag before
disarming and restoring modes. If touchdown is unconfirmed, onboard landing remains active and
the node sends no timed motor cut or controller-mode restore.
A rejected/unavailable fallback service
causes a per-CF emergency-stop request. This needs the server to remain running;
stopping both terminals or losing the radio prevents confirmation of landing.
The onboard landing temporarily uses the onboard position/attitude loops.
An emergency stop can also be sent manually:

```bash
ros2 service call /cf3/emergency std_srvs/srv/Empty '{}'
```

## Software checks

```bash
colcon test --packages-select crazyflie_control --event-handlers console_direct+
colcon test-result --test-result-base build/crazyflie_control --verbose
```

Tests cover sign conventions, yaw wrapping, saturation, estimator decoding,
robot selection, and ROS 2 mission/fallback behavior with a mock server. They
do not connect to a radio or fly a drone.
