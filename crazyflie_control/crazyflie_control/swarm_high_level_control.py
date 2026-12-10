"""Upload relative CSV offsets, fly all enabled server drones together, then land."""

import argparse
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from crazyflie_py import Crazyswarm
from crazyflie_py.uav_trajectory import Polynomial4D, Trajectory
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from tf2_ros import TransformException
import yaml

from .lib.flight_leds import FlightLeds


def load_trajectory(path):
    rows = np.atleast_2d(np.loadtxt(path, delimiter=',', skiprows=1))
    trajectory = Trajectory()
    trajectory.polynomials = [Polynomial4D(row[0], row[1:9], row[9:17],
                                          row[17:25], row[25:33]) for row in rows]
    trajectory.duration = rows[:, 0].sum()
    return trajectory


def select_enabled_drones(allcfs, robots):
    """Allow only explicitly enabled names with matching server radio addresses."""
    enabled = {name: robot for name, robot in robots.items() if robot.get('enabled') is True}
    if not enabled:
        raise RuntimeError('No drones are enabled in crazyflies_yaml_file')
    drones = []
    for name, robot in enabled.items():
        cf = allcfs.crazyfliesByName.get(name)
        if cf is None:
            raise RuntimeError(f'{name}: enabled in YAML but unavailable in the swarm API')
        if cf.uri != robot['uri']:
            raise RuntimeError(f'{name}: YAML URI does not match the running server')
        drones.append(cf)
    return drones


def check_positions(allcfs, timeHelper, drones, duration=2.0, max_drift=0.02, max_age=0.5):
    """Require fresh, finite TF positions that stay within 2 cm for two seconds."""
    lower, upper, positions = {}, {}, {}
    started = time.monotonic()
    while time.monotonic() - started < duration:
        if not rclpy.ok():
            raise InterruptedError('Position check interrupted before arming')
        for cf in drones:
            try:
                transform = allcfs.tf_buffer.lookup_transform(
                    allcfs.tf_reference_frame, cf.tf_frame, Time())
                position = np.array(cf.position)
            except TransformException as error:
                raise RuntimeError(f'{cf.prefix}: position TF unavailable') from error
            age = (allcfs.get_clock().now().nanoseconds
                   - Time.from_msg(transform.header.stamp).nanoseconds) * 1e-9
            if age > max_age or not np.isfinite(position).all():
                raise RuntimeError(f'{cf.prefix}: position TF is stale or invalid')
            lower[cf] = np.minimum(lower.get(cf, position), position)
            upper[cf] = np.maximum(upper.get(cf, position), position)
            drift = float(np.linalg.norm(upper[cf] - lower[cf]))
            if drift > max_drift:
                raise RuntimeError(
                    f'{cf.prefix}: position drift {drift:.3f} m exceeds {max_drift:.3f} m')
            positions[cf] = position
        timeHelper.sleep(0.1)
    return positions


def main():
    # Mission sequence:
    # 1. Load the trajectory, per-drone takeoff heights, and swarm inventory.
    # 2. Connect to the server and select enabled drones with matching URIs.
    # 3. Upload the trajectory and check that tracked positions are stable.
    # 4. Arm the drones, turn their LEDs on, and command takeoff.
    # 5. Move to the trajectory start and run the trajectory relative to each drone.
    # 6. Command landing, disarm, restore normal LEDs, and shut down ROS.
    # 1. Load mission arguments and input files.
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path, nargs='?',
                        default=Path('trajectories/trajectory.csv'),
                        help='Shared CSV with takeoff_heights in the matching YAML')
    parser.add_argument('--timescale', type=float, default=1.0,
                        help='Duration multiplier; 2 means half speed')
    parser.add_argument('--crazyflies-yaml-file', type=Path,
                        default=Path(get_package_share_directory('crazyflie_control')) /
                        'config/crazyflie_single_marker.yaml',
                        help='Inventory whose enabled flags authorize flight commands')
    args = parser.parse_args(remove_ros_args()[1:])

    trajectory = load_trajectory(args.trajectory)
    start = trajectory.eval(0).pos
    with args.trajectory.with_suffix('.yaml').open(encoding='utf-8') as stream:
        takeoff_heights = yaml.safe_load(stream)['takeoff_heights']
    with args.crazyflies_yaml_file.open(encoding='utf-8') as stream:
        robots = yaml.safe_load(stream)['robots']

    # 2. Connect and select the enabled drones.
    swarm = Crazyswarm(reference_frame='mocap', child_frame_template='{name}_mocap')
    allcfs = swarm.allcfs
    drones = select_enabled_drones(allcfs, robots)
    timeHelper = swarm.timeHelper
    timeHelper.sleep(1.0)  # Let the API receive mocap TF before copying positions.
    heights = {cf: takeoff_heights[cf.prefix.strip('/')] for cf in drones}
    allcfs.get_logger().info('Flight commands enabled only for: ' +
                            ', '.join(cf.prefix.strip('/') for cf in drones))

    # 3. Upload the trajectory and verify stable positions before arming.
    for cf in drones:
        cf.uploadTrajectory(0, 0, trajectory)

    allcfs.get_logger().info('Checking enabled drone positions for 2 s (max drift 0.02 m)')
    origins = check_positions(allcfs, timeHelper, drones)
    leds = FlightLeds(allcfs, (cf.prefix.strip('/') for cf in drones))
    # Use addressed commands: broadcasts also reach powered, disabled drones.
    # 4. Arm, turn on LEDs, and begin takeoff.
    for cf in drones:
        cf.arm(True)
    timeHelper.sleep(1.0)
    leds.set_active(True)
    for cf in drones:
        cf.takeoff(targetHeight=float(origins[cf][2] + heights[cf]), duration=3.0)
    timeHelper.sleep(2.0)

    # 5. Move to the start, then execute each drone's relative trajectory.
    for cf in drones:
        cf.goTo(origins[cf] + [0, 0, heights[cf]] + start, yaw=0.0, duration=2.0)
    timeHelper.sleep(3.0)

    # The shared trajectory starts at each drone's own takeoff position/height.
    for cf in drones:
        cf.startTrajectory(0, timescale=args.timescale, relative=True)
    timeHelper.sleep(trajectory.duration * args.timescale + 1.0)

    # 6. Land, disarm, then restore the normal LED sequencer.
    for cf in drones:
        cf.land(targetHeight=float(origins[cf][2] + 0.03), duration=3.0)
    timeHelper.sleep(3.0)
    for cf in drones:
        cf.arm(False)
    leds.set_active(False)
    timeHelper.sleep(0.5)  # Process the asynchronous LED restoration.

    # 6. Release the ROS node after the flight sequence.
    allcfs.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
