#!/usr/bin/env python3
"""Fly one Crazyflie to a 2D goal with independent altitude hold.

The node climbs and follows the goal using streamed velocity commands, then
lands through the Crazyflie land service. Start with the drone on its landing
surface; its initial estimator altitude is the touchdown reference. The obstacle
poses and Crazyflie's ``/cfXX/state_estimate`` must use the same world frame.
The ``target_position`` parameter selects the absolute world XY goal in metres.
"""

import math
import time

import cvxpy as cp
import numpy as np
import rclpy
from crazyflie_py import Crazyswarm
from crazyflie_interfaces.msg import LogDataGeneric
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .configuration import normalize_cf_id
from .state_estimate import decode_state, message_is_fresh

TAKEOFF_ALTITUDE = 1.0
DEFAULT_TARGET_POSITION = [2.4, -2.4]
MAX_SPEED = 0.25
K_Z = 3.0  # 1/s: altitude error (m) -> commanded vertical velocity (m/s).
K_VZ = 0.5  # Damping from measured vertical speed (m/s).
MAX_VERTICAL_SPEED = 1.0  # m/s; independent of planar CBF control
GOAL_THRESHOLD = 0.25
TAKEOFF_SPEED = 0.5  # m/s, velocity-controlled climb.
LAND_SPEED = 0.2  # m/s, used to choose the land trajectory duration.
LAND_DURATION = 2.0  # Minimum duration for the high-level land command.
ALTITUDE_TOLERANCE = 0.05
VERTICAL_SETTLE_SPEED = 0.1
VERTICAL_SETTLE_TIME = 0.5
TOUCHDOWN_HEIGHT = 0.04  # Above the initial, grounded estimator altitude.
CONTROL_RATE_HZ = 50.0
POSES_TOPIC = '/poses'
POSE_FRAME_FALLBACK = 'mocap'
STATE_TIMEOUT = 1.0
STATE_STARTUP_TIMEOUT = 10.0

D_OBS = 0.5
ALPHA = 0.25
K_ATT = 1.0
K_NEAR_OBSTACLES = 10


def altitude_velocity(altitude, vertical_velocity):
    """Hold altitude with position feedback and measured-velocity damping."""
    return float(np.clip(
        K_Z * (TAKEOFF_ALTITUDE - altitude) - K_VZ * vertical_velocity,
        -MAX_VERTICAL_SPEED, MAX_VERTICAL_SPEED))


def filter_nearest_obstacles(current_pos, obstacles, k=K_NEAR_OBSTACLES):
    """Keep the K closest obstacle positions in XY to reduce QP solve time."""
    if obstacles is None or len(obstacles) == 0:
        return np.empty((0, 2), dtype=float)

    obstacles_xy = np.asarray(obstacles, dtype=float).reshape(-1, 2)
    if len(obstacles) <= k:
        return obstacles_xy
    distances = np.linalg.norm(obstacles_xy - current_pos[:2], axis=1)
    return obstacles_xy[np.argsort(distances)[:k]]


def cbf_controller(current_pos, goal_pos, obstacles, k_att=K_ATT,
                   d_obs=D_OBS, alpha=ALPHA, max_speed=MAX_SPEED):
    """Return a 2D CBF-safe world-frame velocity in metres per second."""
    current_pos = np.asarray(current_pos, dtype=float).reshape(-1)
    goal_pos = np.asarray(goal_pos, dtype=float).reshape(-1)
    obstacles = filter_nearest_obstacles(current_pos, obstacles)

    desired_velocity = k_att * (goal_pos[:2] - current_pos[:2])
    velocity = cp.Variable(2)
    constraints = [cp.norm(velocity, 2) <= max_speed]
    for obstacle in obstacles:
        relative = current_pos[:2] - obstacle[:2]
        distance = np.linalg.norm(relative)
        if distance < 1e-6:
            continue
        h = distance - d_obs
        gradient = relative / distance
        constraints.append(gradient @ velocity >= -alpha * h)

    problem = cp.Problem(cp.Minimize(cp.sum_squares(velocity - desired_velocity)),
                         constraints)
    try:
        problem.solve(solver=cp.CLARABEL, verbose=False)
    except (cp.error.SolverError, AttributeError):
        try:
            problem.solve(solver=cp.ECOS, verbose=False)
        except cp.error.SolverError:
            problem.solve(solver=cp.SCS, verbose=False)

    if velocity.value is not None:
        result = np.asarray(velocity.value, dtype=float).reshape(2)
    else:
        # A failed QP must not produce an unconstrained goal-seeking command.
        return np.zeros(2, dtype=float)

    norm = np.linalg.norm(result)
    if norm > max_speed and norm > 1e-12:
        result *= max_speed / norm
    return result


def get_pose(message):
    """Decode state_estimate's XYZ (mm) and yaw (degrees) into SI units.

    The configured order is x, y, z, roll, pitch, yaw, vx, vy, vz.
    Velocity is in mm/s. The planar CBF uses position; the state callback
    decodes measured vertical velocity separately for altitude damping.
    """
    if message is None:
        return None
    try:
        state = decode_state(message.values, time.monotonic(), message.header.frame_id)
    except ValueError:
        return None
    if not state.frame_id:
        return None
    return state.position, math.radians(state.attitude_deg[2]), state.frame_id


def fresh_pose(state, now):
    """Return the latest valid state only while telemetry is fresh."""
    if state['received_at'] is None:
        return None
    if not 0.0 <= now - state['received_at'] <= STATE_TIMEOUT:
        return None
    return state['pose']


def velocity_takeoff(cf, node, time_helper, state, rate_hz, requested_actions):
    """Climb with velocity feedback; wait for settled altitude before XY flight."""
    initial_pose = fresh_pose(state, time.monotonic())
    if initial_pose is None:
        raise RuntimeError('Fresh state is required for velocity takeoff')
    initial_altitude = initial_pose[0][2]
    node.get_logger().info(
        f'Velocity takeoff: start z={initial_altitude:.3f} m, '
        f'absolute target z={TAKEOFF_ALTITUDE:.3f} m, '
        f'requested climb={TAKEOFF_ALTITUDE - initial_altitude:.3f} m')
    timeout = max(10.0, abs(TAKEOFF_ALTITUDE - initial_altitude) / TAKEOFF_SPEED + 5.0)
    deadline = time.monotonic() + timeout
    settled_since = None
    next_progress_log = time.monotonic()
    while rclpy.ok():
        if requested_actions['land']:
            return False
        now = time.monotonic()
        pose = fresh_pose(state, now)
        if pose is None:
            raise RuntimeError('State feedback lost during velocity takeoff')
        if now >= deadline:
            raise RuntimeError('Velocity takeoff did not reach a settled altitude')
        altitude = pose[0][2]
        vz = state['velocity_z']
        command = float(np.clip(
            altitude_velocity(altitude, vz), -TAKEOFF_SPEED, TAKEOFF_SPEED))
        cf.cmdVelocityWorld((0.0, 0.0, command), yawRate=0.0)
        if now >= next_progress_log:
            node.get_logger().info(
                f'Takeoff feedback: z={altitude:.3f} m, vz={vz:.3f} m/s, '
                f'commanded vz={command:.3f} m/s')
            next_progress_log = now + 1.0
        if (abs(TAKEOFF_ALTITUDE - altitude) <= ALTITUDE_TOLERANCE
                and abs(vz) <= VERTICAL_SETTLE_SPEED):
            if settled_since is None:
                settled_since = now
            elif now - settled_since >= VERTICAL_SETTLE_TIME:
                return True
        else:
            settled_since = None
        time_helper.sleepForRate(rate_hz)
    return False


def land_with_service(cf, node, time_helper, state, ground_altitude):
    """Release streamed control before requesting the onboard land trajectory."""
    cf.cmdVelocityWorld((0.0, 0.0, 0.0), yawRate=0.0)
    cf.notifySetpointsStop(remainValidMillisecs=100)
    time_helper.sleep(0.2)
    target_altitude = ground_altitude + TOUCHDOWN_HEIGHT
    pose = state['pose']
    altitude = pose[0][2] if pose is not None else TAKEOFF_ALTITUDE
    duration = max(LAND_DURATION, (altitude - target_altitude) / LAND_SPEED)
    cf.land(targetHeight=target_altitude, duration=duration)
    time_helper.sleep(duration + 0.5)
    # Disarm only if fresh feedback confirms we are near the landing surface.
    pose = fresh_pose(state, time.monotonic())
    if (pose is not None and pose[0][2] <= target_altitude + ALTITUDE_TOLERANCE
            and abs(state['velocity_z']) <= VERTICAL_SETTLE_SPEED):
        cf.arm(False)
    else:
        node.get_logger().warning(
            'Land trajectory requested; touchdown not confirmed, leaving disarm to firmware')


def publish_marker(node, publisher, frame_id, namespace, marker_id, marker_type,
                   position, color, scale, points=None):
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = node.get_clock().now().to_msg()
    marker.ns = namespace
    marker.id = marker_id
    marker.type = marker_type
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.pose.position.x = float(position[0])
    marker.pose.position.y = float(position[1])
    marker.pose.position.z = float(position[2])
    marker.scale.x, marker.scale.y, marker.scale.z = scale
    marker.color.r, marker.color.g, marker.color.b = color
    marker.color.a = 1.0
    marker.lifetime = Duration(seconds=0.5).to_msg()
    if points is not None:
        marker.points = points
    publisher.publish(marker)


def publish_velocity_arrow(node, publisher, frame_id, position, velocity):
    """Draw a pose-based arrow rooted at the drone and aligned with XYZ velocity."""
    speed = float(np.linalg.norm(velocity))
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = node.get_clock().now().to_msg()
    marker.ns = 'control_velocity'
    marker.id = 0
    marker.type = Marker.ARROW
    marker.action = Marker.ADD
    marker.pose.position.x = float(position[0])
    marker.pose.position.y = float(position[1])
    marker.pose.position.z = float(position[2])

    # RViz pose-based arrows extend along local +X. Rotate +X to the velocity.
    if speed > 1e-9:
        direction = np.asarray(velocity, dtype=float) / speed
        dot = float(np.clip(direction[0], -1.0, 1.0))
        if dot < -0.999999:
            quaternion = (0.0, 1.0, 0.0, 0.0)
        else:
            quaternion = np.array(
                [0.0, -direction[2], direction[1], 1.0 + dot], dtype=float)
            quaternion /= np.linalg.norm(quaternion)
    else:
        quaternion = (0.0, 0.0, 0.0, 1.0)
    (marker.pose.orientation.x, marker.pose.orientation.y,
     marker.pose.orientation.z, marker.pose.orientation.w) = quaternion

    marker.scale.x = max(speed * 5.0, 0.001)
    marker.scale.y = 0.025
    marker.scale.z = 0.07
    marker.color.r = 1.0
    marker.color.a = 1.0
    marker.lifetime = Duration(seconds=0.5).to_msg()
    publisher.publish(marker)


def main():
    swarm = Crazyswarm()
    node = swarm.allcfs
    time_helper = swarm.timeHelper
    if not node.crazyflies:
        raise RuntimeError('No Crazyflies were discovered by crazyflie_server')

    if not node.has_parameter('control_rate_hz'):
        node.declare_parameter('control_rate_hz', CONTROL_RATE_HZ)
    control_rate_hz = float(node.get_parameter('control_rate_hz').value)
    if not math.isfinite(control_rate_hz) or control_rate_hz <= 0.0:
        raise ValueError('control_rate_hz must be a finite positive number')

    if not node.has_parameter('target_position'):
        node.declare_parameter('target_position', DEFAULT_TARGET_POSITION)
    target_position = np.asarray(node.get_parameter('target_position').value, dtype=float)
    if target_position.shape != (2,) or not np.isfinite(target_position).all():
        raise ValueError('target_position must contain two finite coordinates [x, y] in metres')

    if not node.has_parameter('crazyflie_id'):
        node.declare_parameter('crazyflie_id', 'cf1')
    crazyflie_id = normalize_cf_id(node.get_parameter('crazyflie_id').value)

    cf = next((
        candidate for candidate in node.crazyflies
        if candidate.prefix.strip('/').rsplit('/', 1)[-1] == crazyflie_id
    ), None)
    if cf is None:
        available_ids = [candidate.prefix.strip('/').rsplit('/', 1)[-1]
                         for candidate in node.crazyflies]
        raise RuntimeError(
            f'Configured Crazyflie {crazyflie_id!r} is not available; '
            f'discovered: {available_ids}')

    obstacle_state = {'points': None, 'frame': '', 'received_at': None}
    drone_state = {'pose': None, 'received_at': None, 'velocity_z': 0.0}
    state_topic = f'{cf.prefix}/state_estimate'
    active = False
    goal_reached = False
    last_obstacle_warning = 0.0
    requested_actions = {'land': False}

    last_state_timestamp = None

    def state_callback(message):
        nonlocal last_state_timestamp
        if message.timestamp == last_state_timestamp or not message_is_fresh(
                node, message, STATE_TIMEOUT):
            return
        pose = get_pose(message)
        if pose is not None:
            last_state_timestamp = message.timestamp
            drone_state['pose'] = pose
            drone_state['velocity_z'] = message.values[8] / 1000.0
            drone_state['received_at'] = time.monotonic()

    node.create_subscription(LogDataGeneric, state_topic, state_callback, qos_profile_sensor_data)
    zero_thrust_pub = node.create_publisher(Twist, f'{cf.prefix}/cmd_vel_legacy', 1)

    velocity_viz_pub = node.create_publisher(Marker, '/control_velocity_viz', 10)
    drone_pose_viz_pub = node.create_publisher(Marker, '/drone_pose_viz', 10)
    goal_viz_pub = node.create_publisher(Marker, '/goal_viz', 10)
    obstacles_viz_pub = node.create_publisher(MarkerArray, '/cbf_obstacles', 10)

    if not node.has_parameter('obstacle_names'):
        node.declare_parameter('obstacle_names', ['box1', 'box2', 'box3'])
    obstacle_names = list(node.get_parameter('obstacle_names').value)
    if not obstacle_names:
        node.get_logger().warning(
            'No obstacle_names configured; CBF will run without obstacle constraints')

    def obstacle_callback(message):
        poses_by_name = {}
        for named_pose in message.poses:
            if named_pose.name in obstacle_names:
                point = named_pose.pose.position
                position = np.array([point.x, point.y, point.z], dtype=float)
                if np.all(np.isfinite(position)):
                    poses_by_name[named_pose.name] = position
        obstacle_state['points'] = poses_by_name
        obstacle_state['frame'] = message.header.frame_id
        obstacle_state['received_at'] = time_helper.time()

        marker_array = MarkerArray()
        for obstacle_id, obstacle_name in enumerate(obstacle_names):
            if obstacle_name not in poses_by_name:
                delete_marker = Marker()
                delete_marker.header.frame_id = message.header.frame_id
                delete_marker.header.stamp = node.get_clock().now().to_msg()
                delete_marker.ns = 'obstacles'
                delete_marker.id = 2 * obstacle_id
                delete_marker.action = Marker.DELETE
                marker_array.markers.append(delete_marker)
                delete_label = Marker()
                delete_label.header = delete_marker.header
                delete_label.ns = 'obstacle_names'
                delete_label.id = 2 * obstacle_id + 1
                delete_label.action = Marker.DELETE
                marker_array.markers.append(delete_label)
                continue

            position = poses_by_name[obstacle_name]
            sphere = Marker()
            sphere.header.frame_id = message.header.frame_id
            sphere.header.stamp = node.get_clock().now().to_msg()
            sphere.ns = 'obstacles'
            sphere.id = 2 * obstacle_id
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = float(position[0])
            sphere.pose.position.y = float(position[1])
            sphere.pose.position.z = float(position[2])
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 2.0 * D_OBS
            sphere.color.r = 1.0
            sphere.color.g = 0.35
            sphere.color.b = 0.0
            sphere.color.a = 0.8
            marker_array.markers.append(sphere)

            label = Marker()
            label.header = sphere.header
            label.ns = 'obstacle_names'
            label.id = 2 * obstacle_id + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = float(position[0])
            label.pose.position.y = float(position[1])
            label.pose.position.z = float(position[2] + D_OBS + 0.1)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.15
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = obstacle_name
            marker_array.markers.append(label)

        obstacles_viz_pub.publish(marker_array)

    node.create_subscription(
        NamedPoseArray, POSES_TOPIC, obstacle_callback, qos_profile_sensor_data)

    def land_service_callback(_request, response):
        requested_actions['land'] = True
        response.success = True
        response.message = f'Landing requested for {cf.prefix}'
        return response

    node.create_service(Trigger, '/cbf/land', land_service_callback)

    node.get_logger().info(
        f'CBF ready for configured drone {crazyflie_id} ({cf.prefix}); '
        f'drone state input: {state_topic}; '
        f'controller rate: {control_rate_hz:g} Hz; '
        f'target XY: {target_position.tolist()} m; '
        f'obstacle input: {POSES_TOPIC}; '
        f'obstacle names: {obstacle_names}. Mission will take off automatically; '
        'it lands when the goal is reached. /cbf/land is available as a manual override.')

    def stop_and_land():
        nonlocal active
        land_with_service(cf, node, time_helper, drone_state, ground_altitude)
        active = False

    state_deadline = time.monotonic() + STATE_STARTUP_TIMEOUT
    while fresh_pose(drone_state, time.monotonic()) is None:
        if not rclpy.ok() or requested_actions['land']:
            return
        if time.monotonic() >= state_deadline:
            raise RuntimeError(
                f'No fresh valid state on {state_topic}; takeoff cancelled')
        rclpy.spin_once(node, timeout_sec=0.1)

    # Start this mission with the drone resting on its landing surface.
    ground_altitude = drone_state['pose'][0][2]
    if TAKEOFF_ALTITUDE <= ground_altitude + TOUCHDOWN_HEIGHT:
        raise RuntimeError('Takeoff altitude must be above the initial landing surface')

    try:
        # Unlock legacy thrust handling before arming for velocity takeoff.
        zero_thrust_pub.publish(Twist())
        time_helper.sleep(0.1)
        cf.arm(True)
        active = True
        node.get_logger().info(
            f'Velocity takeoff {cf.prefix} to {TAKEOFF_ALTITUDE:.2f} m')
        if not velocity_takeoff(cf, node, time_helper, drone_state,
                                control_rate_hz, requested_actions):
            if active and rclpy.ok():
                stop_and_land()
            return
        node.get_logger().info('CBF control active')
        while rclpy.ok():
            if requested_actions['land']:
                requested_actions['land'] = False
                stop_and_land()
                node.get_logger().info('Manual landing complete; exiting CBF mission')
                break

            pose = fresh_pose(drone_state, time.monotonic())
            if active and pose is None:
                node.get_logger().error(
                    f'No fresh valid state on {state_topic}; landing')
                stop_and_land()
                break
            frame_id = pose[2] if pose is not None else POSE_FRAME_FALLBACK
            goal_marker_pos = np.array(
                [target_position[0], target_position[1], TAKEOFF_ALTITUDE], dtype=float)
            publish_marker(node, goal_viz_pub, frame_id, 'goal_position', 0,
                           Marker.SPHERE, goal_marker_pos, (0.0, 1.0, 0.0),
                           (0.3, 0.3, 0.3))

            if active and pose is not None:
                position, _, _ = pose
                velocity_xy = np.zeros(2, dtype=float)
                poses_are_fresh = (
                    obstacle_state['received_at'] is not None
                    and time_helper.time() - obstacle_state['received_at'] <= 1.0
                )
                if poses_are_fresh and obstacle_state['frame'] != frame_id:
                    now = time_helper.time()
                    if now - last_obstacle_warning > 2.0:
                        node.get_logger().error(
                            f'Obstacle pose frame {obstacle_state["frame"]!r} does not '
                            f'match pose frame {frame_id!r}; holding position')
                        last_obstacle_warning = now
                    velocity_xy[:] = 0.0
                elif not poses_are_fresh:
                    now = time_helper.time()
                    if now - last_obstacle_warning > 2.0:
                        node.get_logger().warning(
                            f'No fresh /poses obstacle data; holding '
                            'position until obstacle data arrives')
                        last_obstacle_warning = now
                    velocity_xy[:] = 0.0
                else:
                    # Use only configured obstacles present in this frame.
                    # An empty set produces goal-seeking control with no
                    # obstacle constraints; missing bodies are not retained.
                    obstacle_positions = np.asarray(
                        list(obstacle_state['points'].values()), dtype=float).reshape(-1, 3)
                    velocity_xy = cbf_controller(
                        position[:2], target_position, obstacle_positions[:, :2])

                distance = np.linalg.norm(position[:2] - target_position)
                if distance <= GOAL_THRESHOLD and not goal_reached:
                    goal_reached = True
                    node.get_logger().info('Goal reached; landing')
                if goal_reached:
                    velocity_xy[:] = 0.0

                # Vertical feedback is independent of the planar CBF and keeps
                # the Crazyflie at its takeoff altitude for the whole course.
                velocity_z = altitude_velocity(position[2], drone_state['velocity_z'])
                velocity_xyz = np.array(
                    [velocity_xy[0], velocity_xy[1], velocity_z], dtype=float)

                cf.cmdVelocityWorld(
                    (float(velocity_xyz[0]), float(velocity_xyz[1]),
                     float(velocity_xyz[2])), yawRate=0.0)
                publish_marker(node, drone_pose_viz_pub, frame_id, 'drone_pose', 0,
                               Marker.SPHERE, position, (0.0, 0.4, 1.0),
                               (0.08, 0.08, 0.08))
                publish_velocity_arrow(
                    node, velocity_viz_pub, frame_id, position, velocity_xyz)

                if goal_reached:
                    stop_and_land()
                    node.get_logger().info('Automatic landing complete; CBF mission finished')
                    break

            time_helper.sleepForRate(control_rate_hz)
    except (Exception, KeyboardInterrupt) as exc:
        if active:
            reason = str(exc) or type(exc).__name__
            node.get_logger().error(f'CBF stopped ({reason}); landing via cf.land')
            stop_and_land()
        raise


if __name__ == '__main__':
    main()
