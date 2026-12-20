"""Drive trace checks only, independent of any robot qualification."""
import math

import pytest

pytest.importorskip('rclpy')
from check_f100_workcell_drive import summarize, wheel_travel


def samples():
    return [[i / 10, [min(max(i-20, 0), 40) / 100, min(max(i-70, 0), 40) / 100, 0.],
             [1.36, 0., .545]] for i in range(131)]


def test_displacement_windows_and_temporary_block_motion():
    trace = samples()
    measurements = summarize(trace)
    assert measurements['forward_x_m'] == pytest.approx(.4)
    assert measurements['lateral_y_m'] == pytest.approx(.4)
    assert measurements['passed']
    trace[58][2][0] += .01
    assert not summarize(trace)['passed']


def test_short_lateral_travel_fails_even_with_good_forward_motion():
    trace = samples()
    for _, xyz, _ in trace:
        xyz[1] = min(xyz[1], .15)
    assert not summarize(trace)['passed']


def test_coasting_after_release_cannot_supply_missing_travel():
    trace = samples()
    for t, xyz, _ in trace:
        xyz[1] = min(xyz[1], .14 + max(0., t-11.) * .05)
    result = summarize(trace)
    assert result['lateral_at_release_m'] == pytest.approx(.14)
    assert result['lateral_y_m'] == pytest.approx(.19)
    assert not result['passed']


def test_hub_travel_unwraps_each_wheel_and_keeps_strafe_separate():
    rows = []
    for t, (x, y, _), _ in samples():
        angles = [math.remainder((x + sign*y)/.0762, math.tau) for sign in (-1, 1, 1, -1)]
        rows.append((t, angles))
    wheels = wheel_travel(rows)
    assert wheels['forward']['ideal_x_m'] == pytest.approx(.4)
    assert wheels['forward']['ideal_y_m'] == pytest.approx(0.)
    assert wheels['strafe']['ideal_x_m'] == pytest.approx(0.)
    assert wheels['strafe']['ideal_y_m'] == pytest.approx(.4)
    assert 'error' in wheel_travel([])
    assert 'error' in wheel_travel(rows[:80] + rows[81:])


def test_incomplete_or_discontinuous_odometry_is_rejected():
    trace = samples()
    with pytest.raises(ValueError, match='Incomplete'):
        summarize(trace[:-1])
    with pytest.raises(ValueError, match='Missing'):
        summarize(trace[:42] + trace[43:])
    trace[40][1][2] = float('nan')
    with pytest.raises(ValueError, match='Invalid'):
        summarize(trace)
