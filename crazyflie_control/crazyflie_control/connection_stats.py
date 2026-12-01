"""Receive-side state telemetry metrics, independent of ROS and the GUI."""

from collections import deque
from dataclasses import dataclass
import math
import re


@dataclass(frozen=True)
class RadioDrone:
    name: str
    uri: str
    radio: int
    channel: int
    data_rate: str


def connection_inventory(config):
    """Group enabled physical drones by explicit USB dongle index in their URI."""
    drones, addresses = [], set()
    for name, robot in config['robots'].items():
        if not robot.get('enabled', False):
            continue
        if not re.fullmatch(r'cf[0-9]+', name):
            raise ValueError(f'{name}: expected a drone name such as cf1')
        uri = robot['uri']
        match = re.fullmatch(r'radio://(\d+)/(\d+)/(250K|1M|2M)/([0-9a-fA-F]{10})', uri)
        if match is None or not 0 <= int(match[2]) <= 125:
            raise ValueError(f'{name}: expected radio://USB_INDEX/CHANNEL/RATE/10_HEX_DIGITS')
        identity = (int(match[1]), int(match[2]), match[3], match[4].upper())
        if identity in addresses:
            raise ValueError(f'{name}: duplicate enabled radio URI: {uri}')
        addresses.add(identity)
        drones.append(RadioDrone(name, uri, int(match[1]), int(match[2]), match[3]))
    if not drones:
        raise ValueError('crazyflies_yaml_file must contain at least one enabled physical drone')
    return sorted(drones, key=lambda drone: (int(drone.name[2:]), drone.name))


class StateRate:
    """Measure the last few arrivals, with explicit silence and timeout gaps."""

    def __init__(self, started_at, sample_count=3, deadline_s=0.3):
        if type(sample_count) is not int or sample_count < 2:
            raise ValueError('sample_count must be an integer >= 2')
        if not math.isfinite(deadline_s) or deadline_s <= 0:
            raise ValueError('deadline_s must be finite and positive')
        self.sample_count, self.deadline_s = sample_count, deadline_s
        self.reset(started_at)

    def reset(self, started_at):
        self.started_at = started_at
        self.arrivals = deque(maxlen=self.sample_count)
        self.fresh_times = deque(maxlen=self.sample_count)
        self.recent_stamps, self.stamps = deque(), set()
        self.last_fresh = self.last_timestamp = self.last_gap_s = None
        self.counts = dict(received=0, fresh=0, duplicate=0, stale=0, malformed=0)
        self.max_gap_s, self.timeout_gaps = 0.0, 0

    def add(self, now, timestamp, *, stale=False, malformed=False):
        # Keep only a bounded history for duplicate detection, including warmup.
        cutoff = now - 2.0
        while self.recent_stamps and self.recent_stamps[0][0] <= cutoff:
            _, old = self.recent_stamps.popleft()
            self.stamps.remove(old)
        duplicate = timestamp in self.stamps
        if not duplicate:
            self.stamps.add(timestamp)
            self.recent_stamps.append((now, timestamp))
        # Repeating a single frozen timestamp must stay a duplicate indefinitely.
        duplicate = duplicate or timestamp == getattr(self, 'last_timestamp', None)
        self.last_timestamp = timestamp
        reason = ('malformed' if malformed else 'stale' if stale
                  else 'duplicate' if duplicate else 'fresh')
        self.counts['received'] += 1
        self.counts[reason] += 1
        self.arrivals.append(now)
        if reason == 'fresh':
            if self.last_fresh is not None:
                self.last_gap_s = now - self.last_fresh
                self.max_gap_s = max(self.max_gap_s, self.last_gap_s)
                self.timeout_gaps += int(self.last_gap_s > self.deadline_s)
            self.fresh_times.append(now)
            self.last_fresh = now

    def rate(self, times, now, expected_hz):
        if len(times) < 2 or now - times[-1] > self.deadline_s:
            return 0.0
        # N samples span N-1 intervals. Hold that rate for one normal packet
        # period, then include overdue silence so a frozen stream cannot look OK.
        overdue = max(0.0, now - times[-1] - 1 / expected_hz)
        span = times[-1] - times[0] + overdue
        return (len(times) - 1) / span if span > 0 else 0.0

    def snapshot(self, now, expected_hz, healthy_fraction):
        elapsed = max(0.0, now - self.started_at)
        fresh_hz = self.rate(self.fresh_times, now, expected_hz)
        age = None if self.last_fresh is None else max(0.0, now - self.last_fresh)
        gaps = [b - a for a, b in zip(self.fresh_times, list(self.fresh_times)[1:])]
        recent_max_gap = max([age or 0.0, *gaps])
        return {
            'received_hz': self.rate(self.arrivals, now, expected_hz),
            'fresh_hz': fresh_hz,
            'target_percent': 100 * fresh_hz / expected_hz,
            'age_ms': None if age is None else age * 1000,
            'last_gap_ms': None if self.last_gap_s is None else self.last_gap_s * 1000,
            'recent_max_gap_ms': recent_max_gap * 1000,
            'max_gap_ms': 1000 * max(self.max_gap_s, age or 0.0),
            'timeout_gaps': self.timeout_gaps + int(age is not None and age > self.deadline_s),
            'sample_count': len(self.fresh_times),
            'mean_fresh_hz': self.counts['fresh'] / elapsed if elapsed else 0.0,
            'healthy': (len(self.fresh_times) >= self.sample_count
                        and fresh_hz >= expected_hz * healthy_fraction
                        and recent_max_gap <= self.deadline_s),
            **self.counts,
        }


def radio_summary(drones, rows, expected_hz):
    result = []
    for radio in sorted({drone.radio for drone in drones}):
        members = [drone for drone in drones if drone.radio == radio]
        states = [rows[drone.name] for drone in members]
        result.append({
            'radio': radio, 'drones': len(members),
            'channels': sorted({drone.channel for drone in members}),
            'data_rates': sorted({drone.data_rate for drone in members}),
            'fresh_hz': sum(row['fresh_hz'] for row in states),
            'received_hz': sum(row['received_hz'] for row in states),
            'expected_hz': expected_hz * len(members),
            'target_percent': 100 * sum(row['fresh_hz'] for row in states) / (expected_hz * len(members)),
            'min_drone_hz': min(row['fresh_hz'] for row in states),
            'max_gap_ms': max(row['max_gap_ms'] for row in states),
            'timeout_gaps': sum(row['timeout_gaps'] for row in states),
            'mean_sum_fresh_hz': sum(row['mean_fresh_hz'] for row in states),
            'min_mean_drone_hz': min(row['mean_fresh_hz'] for row in states),
            'healthy': sum(row['healthy'] for row in states),
        })
    return result
