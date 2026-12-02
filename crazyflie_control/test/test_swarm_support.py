"""Check inventory ordering and radio-group markers."""

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from visualization_msgs.msg import Marker

from crazyflie_control.lib.state_estimate import StateEstimate
from crazyflie_control.lib.swarm_support import (
    SwarmDrone, drone_markers, drone_transform, radio_color,
    swarm_inventory,
)


def sample(t, position=(1.0, 2.0, 0.1), velocity=(0.0, 0.0, 0.0)):
    return StateEstimate(np.array(position), np.array(velocity), np.zeros(3), t, 'mocap')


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
