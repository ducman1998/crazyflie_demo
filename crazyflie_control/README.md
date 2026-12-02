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

The server resets onboard estimators during connection. Before another run,
return the drones to their configured initial positions and restart the server
to repeat marker association and estimator reset.

