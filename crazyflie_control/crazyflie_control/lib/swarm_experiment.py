"""Bounded trajectory markers shared by the swarm RViz renderer."""

from itertools import islice

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


TRAJECTORY_POINT_LIMIT = 200


def trajectory_color(name):
    """Give each numeric drone ID a stable, distinct trail color."""
    palette = (
        (0.12, 0.47, 0.71), (0.90, 0.38, 0.04), (0.17, 0.63, 0.17),
        (0.84, 0.15, 0.16), (0.58, 0.40, 0.74), (0.55, 0.34, 0.29),
        (0.80, 0.33, 0.65), (0.45, 0.45, 0.45), (0.60, 0.60, 0.10),
        (0.09, 0.63, 0.70),
    )
    number = int(name[2:]) - 1
    brightness = 1.0 if number // len(palette) % 2 == 0 else 0.65
    return tuple(value * brightness for value in palette[number % len(palette)])


def trajectory_markers(points_by_name, frame_id, stamp, max_points=TRAJECTORY_POINT_LIMIT):
    """Render only the most recent points; accept full recordings or bounded deques."""
    markers = []
    for name, points in points_by_name.items():
        marker = Marker()
        marker.header.frame_id, marker.header.stamp = frame_id, stamp
        marker.ns, marker.id = 'swarm_trajectories', int(name[2:])
        marker.type = Marker.LINE_STRIP
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.012
        marker.color.r, marker.color.g, marker.color.b = trajectory_color(name)
        marker.color.a = 0.9
        visible = list(islice(reversed(points), max_points))
        visible.reverse()
        marker.action = Marker.ADD if len(visible) >= 2 else Marker.DELETE
        marker.points = [Point(x=x, y=y, z=z) for x, y, z in visible]
        markers.append(marker)
    return MarkerArray(markers=markers)
