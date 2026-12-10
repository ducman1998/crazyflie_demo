# Crazyflie swarm control

ROS 2 missions for the enabled single-marker swarm. Run build and launch
commands from `ros2_ws`; see the [workspace setup](../README.md) first.

Executable nodes stay at the top level of the Python package. Shared code lives
in [crazyflie_control/lib/](crazyflie_control/lib/): controllers, CBF filtering,
telemetry readers, inventory/configuration helpers, the common flight lifecycle,
launch setup and visualization helpers. For example:

```python
from crazyflie_control.lib.flight_control import BodyRateCommand
from crazyflie_control.lib.cbf import VelocityCBFFilter
```

`state_estimate_monitor.py` is the debugging executable; its shared state reader
is in `lib/state_estimate.py`. ROS launch and executable names remain the same.

## Files and configuration

| File | Used for |
| --- | --- |
| [config/crazyflie_single_marker.yaml](config/crazyflie_single_marker.yaml) | Enabled drones, radio URIs, initial positions, firmware settings and logs |
| [config/motion_capture_single_marker.yaml](config/motion_capture_single_marker.yaml) | OptiTrack/NatNet input, single-marker geometry and tracking dynamics |
| [rviz/swarm.rviz](rviz/swarm.rviz) | Positions, drone IDs, global axes and bounded trajectory trails |

The offboard launches expose
`FlightOptions` from [swarm_flight.py](crazyflie_control/lib/swarm_flight.py) and their
own mission arguments. Their common launch setup is
[flight_launch.py](crazyflie_control/lib/flight_launch.py).

Set enabled drones' `initial_position` to distinct measured positions in mocap
metres and use the same inventory for the server and mission. The Motion Capture
Tracking node associates unlabeled markers with drone names using those initial
positions, then follows them across consecutive frames. It rejects marker
matches that imply velocities above `dynamics_configurations.default.max_velocity`
in [motion_capture_single_marker.yaml](config/motion_capture_single_marker.yaml),
and publishes the tracked positions on `/poses` and transforms on `/tf`.

A single marker provides position only; its `/tf` orientation is a placeholder.
The drone estimates attitude onboard. Horizontal motion, especially acceleration,
helps the estimator correct yaw drift; hovering alone provides no absolute yaw
reference. See the [Crazyswarm2 tracking notes](https://imrclab.github.io/crazyswarm2/usage.html#motion-capture).

The server resets onboard estimators and restores the default onboard LED
sequencer for every enabled drone during connection. Before another run,
return the drones to their configured initial positions and restart the server
to repeat marker association and estimator reset.


The combined `state_estimate` firmware log uses 22 data bytes: int16 position
and velocity, a uint32 compressed quaternion, and int16 gyro rates. The firmware
logs rates in milliradians per second; the reader converts them to standard body
axes and rad/s. Both local server backends publish the packed quaternion as two
exact 16-bit words (low then high) in `LogDataGeneric.values`, avoiding float32
rounding. The resulting ROS array contains 11 values in the configured order,
with the quaternion occupying two positions. This layout requires these local
server changes; rebuild the server and control packages together after changes.
The default body-rate PID still uses attitude feedback to command rates; custom
controllers can consume `DroneState.angular_velocity` directly.

Flight missions request all onboard LEDs on at takeoff and return them to the
firmware sequencer after landing and disarming. Offboard missions confirm motor
stop before restoration, including recovery landings; the high-level mission waits
for its commanded landing duration. LED updates
are asynchronous and failures are logged without interrupting flight control.
The onboard low-battery LED indication is overridden while the LEDs are on.
