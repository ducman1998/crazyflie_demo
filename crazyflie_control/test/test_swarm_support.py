"""Check estimator drift rejection, inventory ordering, and radio-group markers."""

import numpy as np
import pytest
from types import SimpleNamespace
from builtin_interfaces.msg import Time
from visualization_msgs.msg import Marker

from crazyflie_control.state_estimate import StateEstimate
from crazyflie_control.swarm_support import (
    StationaryWindow, SwarmDrone, altitude_layers, drone_markers, drone_transform, radio_color,
    swarm_inventory,
)
from crazyflie_control.swarm_takeoff_land import SwarmTakeoffLand


def test_altitude_layers_separate_close_neighbors_independently_of_radio_or_id_order():
    drones = [SwarmDrone('cf1', (0, 0, 0), 0), SwarmDrone('cf2', (2, 0, 0), 1),
              SwarmDrone('cf3', (0.05, 0, 0), 1), SwarmDrone('cf4', (2.05, 0, 0), 0)]
    layers = altitude_layers(drones, 2)
    assert layers['cf1'] != layers['cf3']
    assert layers['cf2'] != layers['cf4']
    assert layers == altitude_layers(list(reversed(drones)), 2)
    triangle = [SwarmDrone(f'cf{i + 1}', xy + (0,), 0)
                for i, xy in enumerate(((0, 0), (0.05, 0), (0.025, 0.0433)))]
    assert set(altitude_layers(triangle, 3).values()) == {0, 1, 2}
    assert altitude_layers([drones[0]], 3) == {'cf1': 0}


def test_layered_height_profiles_start_at_ground_hold_layer_and_land_at_own_ground():
    drone = SimpleNamespace(ground_z=0.13, flight_height=0.80)
    node = SimpleNamespace(takeoff_height=0.50, height_trajectory=(0.13, 0.50, 3.0))
    target = lambda z: SwarmTakeoffLand.target_height(node, drone, z)
    assert target(0.13) == pytest.approx(0.13)
    assert target(0.315) == pytest.approx(0.465)
    assert target(0.50) == pytest.approx(0.80)
    # Hold/rotation keep the completed ascent profile; descent shares timing
    # across layers but ends at each drone's measured floor/marker offset.
    node.height_trajectory = (0.50, 0.13, 3.0)
    assert target(0.50) == pytest.approx(0.80)
    assert target(0.315) == pytest.approx(0.465)
    assert target(0.13) == pytest.approx(0.13)


def sample(t, position=(1.0, 2.0, 0.1), velocity=(0.0, 0.0, 0.0)):
    return StateEstimate(np.array(position), np.array(velocity), np.zeros(3), t, 'mocap')


def assessment(window):
    return window.assess(np.array([1.0, 2.0, 0.1]), 0.15, 0.04, 0.02, 0.10)


def test_small_stationary_jitter_passes_but_slow_monotonic_drift_fails():
    stable = StationaryWindow(3.0, 0.3)
    drifting = StationaryWindow(3.0, 0.3)
    # The drift stays inside the initial-position tolerance; spread alone would
    # pass. The difference between half-window means must still reject it.
    for t in np.linspace(0, 3, 61):
        stable.append(sample(t, (1.0 + 0.003 * np.sin(t * 8), 2.0, 0.1)))
        drifting.append(sample(t, (1.0 + 0.0133 * t, 2.0, 0.1)))
    assert assessment(stable)[0]
    assert not assessment(drifting)[0]


@pytest.mark.parametrize('position,velocity', [
    ((1.3, 2.0, 0.1), (0.0, 0.0, 0.0)),
    ((1.0, 2.0, 0.1), (0.11, 0.0, 0.0)),
])
def test_wrong_initial_position_and_nonstationary_velocity_fail(position, velocity):
    window = StationaryWindow(3.0, 0.3)
    for t in np.linspace(0, 3, 61):
        window.append(sample(t, position, velocity))
    assert not assessment(window)[0]


def test_frozen_samples_and_telemetry_gaps_require_a_new_full_window():
    window = StationaryWindow(3.0, 0.3)
    for _ in range(100):
        window.append(sample(1.0))
    assert len(window.samples) == 1
    assert not assessment(window)[0]
    for t in np.linspace(1, 4, 61):
        window.append(sample(t))
    assert assessment(window)[0]
    window.append(sample(5.0))
    assert len(window.samples) == 1
    assert not assessment(window)[0]


def inventory():
    return {'robots': {
        'cf10': {'enabled': True, 'initial_position': [1, 0, 0],
                 'uri': 'radio://1/30/2M/E7E7E7E710'},
        'cf3': {'enabled': False},
        'cf2': {'enabled': True, 'initial_position': [0, 0, 0],
                'uri': 'radio://0/20/2M/E7E7E7E702'},
    }}


def test_inventory_uses_numeric_order_and_enabled_flags():
    drones = swarm_inventory(inventory())
    assert [(d.name, d.radio) for d in drones] == [('cf2', 0), ('cf10', 1)]


def test_duplicate_seeds_and_unknown_radio_groups_are_rejected():
    config = inventory()
    config['robots']['cf10']['initial_position'] = [0, 0, 0]
    with pytest.raises(ValueError, match='distinct'):
        swarm_inventory(config)
    config = inventory()
    config['robots']['cf10']['uri'] = 'radio://*/30/2M/E7E7E7E710'
    with pytest.raises(ValueError, match='explicit USB radio index'):
        swarm_inventory(config)


def test_rviz_positions_labels_and_radio_colors():
    state = sample(1.0, (0.3, -0.5, 1.2))
    drone = SwarmDrone('cf11', (0, 0, 0), 0)
    body, label = drone_markers(drone, state, 'mocap', Time()).markers
    assert body.pose.position.z == 1.2
    assert label.text == 'cf11-0'
    assert label.type == Marker.TEXT_VIEW_FACING
    assert body.id == label.id == 11
    other = drone_markers(SwarmDrone('cf12', (1, 0, 0), 0), state, 'mocap', Time()).markers[0]
    assert body.color == other.color
    assert radio_color(0) != radio_color(1)
    stale = drone_markers(drone, state, 'mocap', Time(), stale=True).markers
    assert stale[0].color.r == stale[0].color.g == stale[0].color.b
    assert 'STALE' in stale[1].text
    waiting = drone_markers(drone, None, 'mocap', Time()).markers
    assert waiting[0].action == Marker.DELETE
    assert 'waiting' in waiting[1].text


@pytest.mark.parametrize('attitude,quaternion', [
    ((0, 0, 0), (0, 0, 0, 1)),
    ((0, 0, 90), (0, 0, np.sqrt(0.5), np.sqrt(0.5))),
    ((90, 0, 0), (np.sqrt(0.5), 0, 0, np.sqrt(0.5))),
    # Positive firmware pitch lifts the nose (+X), opposite standard pitch.
    ((0, 90, 0), (0, -np.sqrt(0.5), 0, np.sqrt(0.5))),
])
def test_drone_tf_tracks_estimated_position_and_attitude(attitude, quaternion):
    drone = SwarmDrone('cf11', (0, 0, 0), 0)
    state = StateEstimate(np.array([0.3, -0.5, 1.2]), np.zeros(3),
                          np.array(attitude), 1.0, 'mocap')
    stamp = Time(sec=12)
    transform = drone_transform(drone, state, 'mocap', stamp)
    assert transform.header.frame_id == 'mocap' and transform.header.stamp == stamp
    assert transform.child_frame_id == 'cf11'
    translation, rotation = transform.transform.translation, transform.transform.rotation
    np.testing.assert_allclose([translation.x, translation.y, translation.z], state.position)
    np.testing.assert_allclose([rotation.x, rotation.y, rotation.z, rotation.w], quaternion,
                               atol=1e-12)
