"""Check trajectory geometry, smooth endpoints, and analytic derivatives."""

import numpy as np
import pytest

from crazyflie_control.body_rate_control import Reference
from crazyflie_control.body_rate_trajectories import circle_reference, line_reference


@pytest.mark.parametrize('field,value', [
    ('position', [1, 2]), ('position', [0, float('nan'), 0]),
    ('velocity', [float('inf'), 0, 0]), ('acceleration', [0, 0]),
    ('yaw_deg', float('nan')),
])
def test_invalid_reference_rejected(field, value):
    arguments = {'position': [0, 0, 1], field: value}
    with pytest.raises(ValueError):
        Reference(**arguments)


def test_reference_copies_inputs_and_has_independent_zero_defaults():
    position = np.array([0.0, 0.0, 1.0])
    first, second = Reference(position), Reference(position)
    position[0] = 99
    first.velocity[0] = 1
    assert first.position[0] == 0 and second.velocity[0] == 0


def test_line_reaches_endpoint_and_stops():
    start, end = np.array([0.1, -0.2, 0.3]), np.array([0.1, -0.2, 1.3])
    halfway = line_reference(2, start, end, 4, yaw_deg=30)
    np.testing.assert_allclose(halfway.position, [0.1, -0.2, 0.8])
    np.testing.assert_allclose(halfway.velocity, [0, 0, 0.25])
    assert halfway.yaw_deg == 30
    for t in (4, 5):
        reference = line_reference(t, start, end, 4)
        np.testing.assert_allclose(reference.position, end)
        np.testing.assert_allclose(reference.velocity, np.zeros(3))


def test_circle_starts_and_ends_at_origin_with_zero_speed_and_acceleration():
    start = np.array([0.1, -0.2, 1.3])
    for t in (-1, 0, 8, 9):
        reference = circle_reference(t, start, 0.2, 8, yaw_deg=30)
        np.testing.assert_allclose(reference.position, start, atol=1e-12)
        np.testing.assert_allclose(reference.velocity, np.zeros(3), atol=1e-12)
        np.testing.assert_allclose(reference.acceleration, np.zeros(3), atol=1e-12)
        assert reference.yaw_deg == 30
    center = start[:2] - [0.2, 0]
    for t in np.linspace(0, 8, 25):
        reference = circle_reference(t, start, 0.2, 8)
        assert np.linalg.norm(reference.position[:2] - center) == pytest.approx(0.2)
        assert reference.position[2] == start[2]


@pytest.mark.parametrize('t', [0.5, 2.0, 4.0, 6.5])
def test_circle_derivatives_match_numerical_differences(t):
    step = 1e-4
    previous, current, following = (
        circle_reference(time, [0, 0, 1], 0.2, 8) for time in (t - step, t, t + step))
    np.testing.assert_allclose(current.velocity, (following.position - previous.position) / (2 * step),
                               atol=1e-8)
    np.testing.assert_allclose(current.acceleration,
                               (following.velocity - previous.velocity) / (2 * step), atol=1e-8)
