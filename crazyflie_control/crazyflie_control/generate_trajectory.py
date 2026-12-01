"""Save one shared trajectory and takeoff heights for all 40 drones."""

import argparse
from pathlib import Path

import numpy as np
import yaml


def assign_layers(positions, count):
    """Prefer different layers for nearby XY positions; ignore enabled flags."""
    xy = np.asarray(positions)[:, :2]
    distances = np.sum((xy[:, None] - xy[None, :])**2, axis=2)
    weights = 1 / np.maximum(distances, 1e-6)**2
    np.fill_diagonal(weights, 0)
    layers = np.full(len(positions), -1, dtype=int)
    occupancy = np.zeros(count, dtype=int)
    for index in sorted(range(len(positions)), key=lambda i: -weights[i].sum()):
        layer = min(range(count), key=lambda k: (
            weights[index, layers == k].sum(), occupancy[k], k))
        layers[index] = layer
        occupancy[layer] += 1
    return layers


def generate(waypoints, duration):
    """Minimum-jerk segments, with zero velocity/acceleration at each waypoint."""
    rows = []
    for start, end in zip(waypoints[:-1], waypoints[1:]):
        coefficients = np.zeros((4, 8))  # x, y, z, yaw; ascending powers of seconds
        coefficients[:3, 0] = start
        delta = np.asarray(end) - start
        coefficients[:3, 3] = 10 * delta / duration**3
        coefficients[:3, 4] = -15 * delta / duration**4
        coefficients[:3, 5] = 6 * delta / duration**5
        rows.append(np.r_[duration, coefficients.ravel()])
    return np.array(rows)


def visualize(rows, origins, layers, takeoff_heights):
    """Animate all 40 drones at configured XY positions and assigned heights."""
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    ends = np.cumsum(rows[:, 0])
    times = np.linspace(0, ends[-1], int(ends[-1] * 30) + 1)
    path = []
    for t in times:
        index = min(np.searchsorted(ends, t), len(rows) - 1)
        local_t = t - (ends[index - 1] if index else 0)
        coefficients = rows[index, 1:25].reshape(3, 8)
        path.append(coefficients @ (local_t ** np.arange(8)))
    points = np.array([origin + [0, 0, takeoff_heights[name]] + np.array(path)
                       for name, origin in origins.items()])

    fig, (ax, height_ax) = plt.subplots(1, 2, figsize=(10, 4))
    colors = plt.get_cmap('tab10')(layers % 10)
    shown_layers = set()
    for path, color, layer in zip(points, colors, layers):
        ax.plot(*path[:, :2].T, color=color, alpha=0.2)
        label = f'Layer {layer + 1}' if layer not in shown_layers else None
        height_ax.plot(times, path[:, 2], color=color, alpha=0.5, label=label)
        shown_layers.add(layer)
    marker = ax.scatter(points[:, 0, 0], points[:, 0, 1], c=colors)
    labels = [ax.text(*point[:2], name, fontsize=7)
              for point, name in zip(points[:, 0], origins)]
    ax.set(xlabel='Mocap x [m]', ylabel='Mocap y [m]')
    ax.set_aspect('equal', adjustable='datalim')
    height_marker = height_ax.scatter(np.zeros(len(points)), points[:, 0, 2], c=colors)
    height_ax.set(xlabel='Time [s]', ylabel='Mocap z [m]')
    height_ax.legend()
    fig.tight_layout()

    def update(frame):
        marker.set_offsets(points[:, frame, :2])
        for label, point in zip(labels, points[:, frame]):
            label.set_position(point[:2])
        height_marker.set_offsets(np.column_stack((
            np.full(len(points), times[frame]), points[:, frame, 2])))
        ax.set_title(f't = {times[frame]:.2f} / {ends[-1]:.2f} s')
        return marker, height_marker, *labels

    animation = FuncAnimation(fig, update, frames=len(times),
                              interval=1000 * times[-1] / (len(times) - 1), repeat=False)
    plt.show()
    return animation


def main():
    from ament_index_python.packages import get_package_share_directory

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('trajectories/trajectory.csv'),
                        help='Shared trajectory CSV; takeoff heights saved in a matching YAML')
    parser.add_argument('--crazyflies-yaml-file', type=Path,
                        default=Path(get_package_share_directory('crazyflie_control')) /
                        'config/crazyflie_single_marker.yaml')
    parser.add_argument('--altitudes', '--altitude-layers', type=int, default=2,
                        choices=range(1, 41), help='Number of altitude layers (default: 2)')
    parser.add_argument('--altitude-spacing', type=float, default=0.15,
                        help='Vertical distance between layers in metres (default: 0.15)')
    parser.add_argument('--segment-duration', type=float, default=3.0, help='Seconds per edge')
    parser.add_argument('--size', type=float, default=0.5, help='Default square side in metres')
    parser.add_argument('--height', type=float, default=0.5, help='Default height above initial z')
    parser.add_argument('--waypoint', type=float, nargs=3, action='append', metavar=('X', 'Y', 'Z'),
                        help='Repeat for waypoints relative to takeoff position, including start/end')
    parser.add_argument('--visualize', action='store_true')
    args = parser.parse_args()
    size = args.size
    waypoints = np.array(args.waypoint or [
        [0, 0, 0], [size, 0, 0], [size, size, 0],
        [0, size, 0], [0, 0, 0],
    ])
    if len(waypoints) < 2 or args.segment_duration <= 0 or args.altitude_spacing <= 0:
        parser.error('Provide two or more waypoints and positive duration/altitude spacing')
    with args.crazyflies_yaml_file.open(encoding='utf-8') as stream:
        robots = yaml.safe_load(stream)['robots']
    names = [f'cf{i}' for i in range(1, 41)]
    origins = {name: np.array(robots[name]['initial_position']) for name in names}
    layers = assign_layers(list(origins.values()), args.altitudes)
    takeoff_heights = {name: float(args.height + layer * args.altitude_spacing)
                       for name, layer in zip(names, layers)}
    rows = generate(waypoints, args.segment_duration)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    header = ','.join(['duration'] + [f'{axis}^{i}' for axis in ('x', 'y', 'z', 'yaw')
                                     for i in range(8)])
    np.savetxt(args.output, rows, delimiter=',', header=header, comments='', fmt='%.12g')
    heights_file = args.output.with_suffix('.yaml')
    with heights_file.open('w', encoding='utf-8') as stream:
        yaml.safe_dump({'takeoff_heights': takeoff_heights}, stream, sort_keys=False)
    print(f'Saved shared trajectory to {args.output} ({rows[:, 0].sum():g} s)')
    print(f'Saved 40 takeoff heights to {heights_file}: '
          f'{args.altitudes} layers, {args.height:g} m base, {args.altitude_spacing:g} m spacing')
    if args.visualize:
        visualize(rows, origins, layers, takeoff_heights)


if __name__ == '__main__':
    main()
