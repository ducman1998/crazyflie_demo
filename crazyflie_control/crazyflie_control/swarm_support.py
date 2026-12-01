"""Inventory, stationary-estimator checks, and RViz markers for swarm flights."""

from collections import deque
from dataclasses import dataclass
import colorsys
import re

import numpy as np
from geometry_msgs.msg import Point, TransformStamped
from rclpy.duration import Duration
from visualization_msgs.msg import Marker, MarkerArray

from .configuration import normalize_cf_id


@dataclass(frozen=True)
class SwarmDrone:
    name: str
    initial_position: tuple
    radio: int


def swarm_inventory(config):
    """Read enabled cfN entries, preserving their physical USB radio groups."""
    drones, ids, positions = [], set(), set()
    for name, robot in config['robots'].items():
        if not robot['enabled']:
            continue
        normalize_cf_id(name)
        number = int(name[2:])
        if number in ids:
            raise ValueError(f'Duplicate numeric Crazyflie ID: {name}')
        ids.add(number)
        position = np.asarray(robot['initial_position'], dtype=float)
        if position.shape != (3,) or not np.isfinite(position).all():
            raise ValueError(f'{name}: initial_position must contain three finite coordinates')
        position = tuple(float(value) for value in position)
        if position in positions:
            raise ValueError('Enabled drones need distinct measured initial_position values')
        positions.add(position)
        match = re.fullmatch(r'radio://(\d+)/\d+/(?:250K|1M|2M)/[0-9a-fA-F]+', robot['uri'])
        if match is None:
            raise ValueError(f'{name}: use an explicit USB radio index in uri (radio://0/...)')
        drones.append(SwarmDrone(name, position, int(match[1])))
    if not drones:
        raise ValueError('crazyflies_yaml_file must contain at least one enabled drone')
    return sorted(drones, key=lambda drone: int(drone.name[2:]))


def altitude_layers(drones, count):
    """Prefer different layers for close XY neighbors, independent of radio/ID."""
    if type(count) is not int or not 1 <= count <= 5:
        raise ValueError('altitude_layers must be an integer from 1 to 5')
    drones = sorted(drones, key=lambda drone: int(drone.name[2:]))
    count = min(count, len(drones))
    xy = np.array([drone.initial_position[:2] for drone in drones])
    distance_squared = np.sum((xy[:, None] - xy[None, :]) ** 2, axis=2)
    # Strongly penalize putting immediate neighbors on the same layer. Assign
    # the densest part first, with occupancy and numeric ID breaking ties.
    weights = 1 / np.maximum(distance_squared, 1e-6) ** 2
    np.fill_diagonal(weights, 0.0)
    assigned, occupancy = {}, [0] * count
    for i in sorted(range(len(drones)), key=lambda i: -float(weights[i].sum())):
        layer = min(range(count), key=lambda layer: (
            sum(weights[i, j] for j, other in assigned.items() if other == layer),
            occupancy[layer], layer))
        assigned[i] = layer
        occupancy[layer] += 1
    return {drone.name: assigned[i] for i, drone in enumerate(drones)}


class StationaryWindow:
    """Use distinct received samples; a frozen packet never fills the window."""

    def __init__(self, seconds, max_gap, min_samples=20):
        self.seconds, self.max_gap, self.min_samples = seconds, max_gap, min_samples
        self.samples = deque()

    def clear(self):
        self.samples.clear()

    def append(self, state):
        if self.samples and state.received_at <= self.samples[-1].received_at:
            return
        if self.samples and state.received_at - self.samples[-1].received_at > self.max_gap:
            self.clear()
        self.samples.append(state)
        cutoff = state.received_at - self.seconds
        # Retain one boundary sample so the measured span covers the full window.
        while len(self.samples) > 1 and self.samples[1].received_at <= cutoff:
            self.samples.popleft()

    def assess(self, initial_position, initial_tolerance, max_spread, max_drift, max_speed):
        if (len(self.samples) < self.min_samples
                or self.samples[-1].received_at - self.samples[0].received_at < self.seconds):
            return False, f'collecting {self.seconds:g} s of distinct state samples'
        positions = np.array([state.position for state in self.samples])
        spread = float(np.linalg.norm(np.ptp(positions, axis=0)))
        middle = len(positions) // 2
        drift = float(np.linalg.norm(
            positions[middle:].mean(axis=0) - positions[:middle].mean(axis=0)))
        error = float(np.max(np.linalg.norm(positions - initial_position, axis=1)))
        speed = max(float(np.linalg.norm(state.velocity)) for state in self.samples)
        detail = (f'spread={spread:.3f} m, drift={drift:.3f} m, '
                  f'initial error={error:.3f} m, speed={speed:.3f} m/s')
        return (error <= initial_tolerance and spread <= max_spread
                and drift <= max_drift and speed <= max_speed), detail


def radio_color(radio):
    palette = ((0.15, 0.55, 1.0), (1.0, 0.5, 0.1), (0.2, 0.85, 0.35),
               (0.7, 0.35, 1.0), (1.0, 0.25, 0.4))
    return (palette[radio] if radio < len(palette)
            else colorsys.hsv_to_rgb((radio * 0.61803398875) % 1, 0.7, 0.95))


def global_frame_markers(frame_id, stamp):
    """Draw labelled metre-long XYZ axes at the estimator frame's origin."""
    markers = []

    def make_marker(number, kind, color):
        marker = Marker()
        marker.header.frame_id, marker.header.stamp = frame_id, stamp
        marker.ns, marker.id = 'global_frame', number
        marker.type, marker.action = kind, Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        marker.lifetime = Duration(seconds=1.0).to_msg()
        markers.append(marker)
        return marker

    for axis, (name, color) in enumerate((
            ('+X', (1.0, 0.15, 0.15)),
            ('+Y', (0.15, 1.0, 0.15)),
            ('+Z', (0.15, 0.4, 1.0)))):
        endpoint = [0.0, 0.0, 0.0]
        endpoint[axis] = 1.0
        arrow = make_marker(axis * 2, Marker.ARROW, color)
        arrow.points = [Point(), Point(x=endpoint[0], y=endpoint[1], z=endpoint[2])]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.02, 0.06, 0.12
        label = make_marker(axis * 2 + 1, Marker.TEXT_VIEW_FACING, color)
        label.pose.position.x, label.pose.position.y, label.pose.position.z = (
            value * 1.12 for value in endpoint)
        label.scale.z, label.text = 0.12, name

    origin = make_marker(6, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0))
    origin.pose.position.x = origin.pose.position.y = -0.15
    origin.pose.position.z = 0.10
    origin.scale.z, origin.text = 0.10, f'{frame_id}\n(0,0,0)'
    return MarkerArray(markers=markers)


def drone_transform(drone, state, frame_id, stamp):
    """Convert the combined estimator sample to a standard body-to-world TF."""
    # Firmware stabilizer.pitch has the opposite sign to right-handed pitch.
    half_angles = np.deg2rad(state.attitude_deg * [1, -1, 1]) / 2
    sr, sp, sy = np.sin(half_angles)
    cr, cp, cy = np.cos(half_angles)
    transform = TransformStamped()
    transform.header.frame_id, transform.header.stamp = frame_id, stamp
    transform.child_frame_id = drone.name
    translation, rotation = transform.transform.translation, transform.transform.rotation
    translation.x, translation.y, translation.z = (float(value) for value in state.position)
    rotation.x = float(sr * cp * cy - cr * sp * sy)
    rotation.y = float(cr * sp * cy + sr * cp * sy)
    rotation.z = float(cr * cp * sy - sr * sp * cy)
    rotation.w = float(cr * cp * cy + sr * sp * sy)
    return transform


def drone_markers(drone, state, frame_id, stamp, stale=False):
    """Draw measured positions; a missing estimate gets only a waiting label."""
    position = drone.initial_position if state is None else state.position
    color = (0.5, 0.5, 0.5) if stale or state is None else radio_color(drone.radio)
    markers = []
    for namespace, kind in (('swarm_positions', Marker.SPHERE),
                            ('swarm_ids', Marker.TEXT_VIEW_FACING)):
        marker = Marker()
        marker.header.frame_id, marker.header.stamp = frame_id, stamp
        marker.ns, marker.id = namespace, int(drone.name[2:])
        marker.type, marker.action = kind, Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = (
            float(value) for value in position)
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        marker.lifetime = Duration(seconds=1.0).to_msg()
        if kind == Marker.SPHERE:
            marker.scale.x = marker.scale.y = marker.scale.z = 0.12
            if state is None:
                marker.action = Marker.DELETE
        else:
            marker.pose.position.z += 0.18
            marker.scale.z = 0.14
            suffix = ' waiting' if state is None else (' STALE' if stale else '')
            marker.text = f'{drone.name}-{drone.radio}{suffix}'
        markers.append(marker)
    return MarkerArray(markers=markers)
