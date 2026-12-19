"""Drive trace checks only, independent of any robot qualification."""
import pytest

pytest.importorskip('rclpy')
from check_f100_workcell_drive import summarize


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


def test_incomplete_or_discontinuous_odometry_is_rejected():
    trace = samples()
    with pytest.raises(ValueError, match='Incomplete'):
        summarize(trace[:-1])
    with pytest.raises(ValueError, match='Missing'):
        summarize(trace[:42] + trace[43:])
    trace[40][1][2] = float('nan')
    with pytest.raises(ValueError, match='Invalid'):
        summarize(trace)
