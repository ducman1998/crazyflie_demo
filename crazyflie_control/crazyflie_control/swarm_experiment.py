"""Keep live trajectory trails and export one swarm experiment after flight."""

import csv
from datetime import datetime, timezone
from itertools import islice
import math
from pathlib import Path
import time
import uuid

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
import yaml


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


class SwarmExperiment:
    """Record in memory during control; write CSV and plots only after cleanup."""

    COLUMNS = (
        'drone', 'time_s', 'ros_time_ns', 'phase',
        'x_m', 'y_m', 'z_m', 'vx_m_s', 'vy_m_s', 'vz_m_s',
        'roll_deg', 'pitch_deg', 'yaw_deg',
        'mocap_x_m', 'mocap_y_m', 'mocap_z_m',
        'reference_z_m', 'command_vz_m_s', 'supervisor_info', 'landing_cutoff',
    )
    MAX_TRAIL_POINTS = TRAJECTORY_POINT_LIMIT

    def __init__(self, directory, frame_id, names):
        self.root = Path(directory).expanduser().resolve()
        self.frame_id = frame_id
        self.points = {name: [] for name in names}
        self.rows, self.last_sample = [], {}
        self.started_at = self.ended_at = None
        self.directory = None
        self.metadata = {}
        self.saved, self.plot_error = False, None

    def start(self, settings):
        """Check the output directory before arming and begin a fresh recording."""
        now = datetime.now(timezone.utc)
        self.directory = self.root / (now.strftime('%Y%m%dT%H%M%SZ_') + uuid.uuid4().hex[:8])
        self.directory.mkdir(parents=True)
        self.metadata = {
            'format_version': 1, 'started_at_utc': now.isoformat(),
            'frame_id': self.frame_id, 'status': 'recording',
            'attitude_convention': 'firmware stabilizer RPY in degrees (legacy pitch sign)',
            'settings': settings,
        }
        (self.directory / 'experiment.yaml').write_text(
            yaml.safe_dump(self.metadata, sort_keys=False), encoding='utf-8')
        self.started_at = time.monotonic()

    def record(self, name, state, ros_time_ns, phase, mocap=None, reference_z=None,
               command_vz=None, supervisor=None, landing_cutoff=False):
        """Keep distinct, post-start estimator samples without writing to disk."""
        if self.started_at is None or self.ended_at is not None:
            return
        if (state.received_at < self.started_at
                or state.received_at <= self.last_sample.get(name, -math.inf)):
            return
        self.last_sample[name] = state.received_at
        position = tuple(float(value) for value in state.position)
        values = (
            name, state.received_at - self.started_at, int(ros_time_ns), phase,
            *position, *(float(value) for value in state.velocity),
            *(float(value) for value in state.attitude_deg),
            *((None, None, None) if mocap is None else (float(value) for value in mocap)),
            reference_z, command_vz, supervisor, landing_cutoff,
        )
        self.rows.append(dict(zip(self.COLUMNS, values)))
        self.points[name].append(position)

    def finish(self, status, error=None, final_state=None):
        """Freeze the experiment while keeping its trails available in RViz."""
        if self.started_at is None or self.ended_at is not None:
            return
        self.ended_at = time.monotonic()
        self.metadata.update(
            status=status, error=error, final_state=final_state,
            finished_at_utc=datetime.now(timezone.utc).isoformat(),
            duration_s=self.ended_at - self.started_at)

    def markers(self, stamp):
        """Draw the latest 200 points, preserving all samples in the CSV."""
        return trajectory_markers(self.points, self.frame_id, stamp, self.MAX_TRAIL_POINTS)

    def save(self):
        """Export data first, then a standalone trajectory and altitude overview."""
        if self.directory is None or self.saved:
            return self.directory
        if self.ended_at is None:
            self.finish('interrupted')
        temporary = self.directory / 'telemetry.csv.tmp'
        with temporary.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=self.COLUMNS)
            writer.writeheader()
            writer.writerows(self.rows)
        temporary.replace(self.directory / 'telemetry.csv')
        self.metadata['samples_per_drone'] = {
            name: len(points) for name, points in self.points.items()}
        try:
            self._save_plot()
        except Exception as error:
            # A plotting problem must not discard the experiment's raw data.
            self.plot_error = str(error)
            self.metadata['plot_error'] = self.plot_error
        temporary = self.directory / 'experiment.yaml.tmp'
        temporary.write_text(yaml.safe_dump(self.metadata, sort_keys=False), encoding='utf-8')
        temporary.replace(self.directory / 'experiment.yaml')
        self.saved = True
        return self.directory

    def _save_plot(self):
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure

        figure = Figure(figsize=(14, 4.5), constrained_layout=True)
        FigureCanvasAgg(figure)
        path_axes = figure.add_subplot(131)
        vertical_axes = figure.add_subplot(132)
        height_axes = figure.add_subplot(133)
        for name, points in self.points.items():
            if not points:
                continue
            color = trajectory_color(name)
            x, y, z = zip(*points)
            path_axes.plot(x, y, color=color, label=name)
            vertical_axes.plot(x, z, color=color, label=name)
            for axes, coordinates in ((path_axes, (x, y)), (vertical_axes, (x, z))):
                axes.scatter(coordinates[0][0], coordinates[1][0], color=color, marker='o')
                axes.scatter(coordinates[0][-1], coordinates[1][-1], color=color, marker='x')
            rows = [row for row in self.rows if row['drone'] == name]
            height_axes.plot([row['time_s'] for row in rows], z, color=color, label=name)
            measured = [row for row in rows if row['mocap_z_m'] is not None]
            if measured:
                height_axes.plot([row['time_s'] for row in measured],
                                 [row['mocap_z_m'] for row in measured],
                                 color=color, linestyle='--', alpha=0.6)
        path_axes.set(xlabel='X (m)', ylabel='Y (m)', title='XY trajectories (o start, x end)')
        path_axes.set_aspect('equal', adjustable='datalim')
        vertical_axes.set(xlabel='X (m)', ylabel='Z (m)', title='XZ trajectories')
        height_axes.set(xlabel='Time since recording started (s)', ylabel='Z (m)',
                        title='Altitude: estimator solid, mocap dashed')
        for axes in (path_axes, vertical_axes, height_axes):
            axes.grid(True, alpha=0.3)
        if self.rows:
            path_axes.legend()
            height_axes.legend()
        figure.suptitle(f'Swarm experiment in {self.frame_id} — {self.metadata["status"]}')
        figure.savefig(self.directory / 'overview.png', dpi=160)
