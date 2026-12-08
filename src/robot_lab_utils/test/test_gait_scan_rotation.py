"""V7: the snake's virtual drive scan keeps a fixed angle grid (2026-12-08)."""
import math

import pytest

pytest.importorskip('rclpy')
from robot_lab_utils.gait_sensor_relay import rotated_ranges


def test_a_full_turn_scan_rotates_by_shifting_beams():
    n = 360
    increment = 2 * math.pi / n
    ranges = [float(i) for i in range(n)]
    out = rotated_ranges(ranges, -math.pi, increment, math.radians(10.))
    # The beam now at angle a held the source beam at a - 10 deg.
    assert out[100] == 90. and out[5] == 355.
    assert rotated_ranges(ranges, -math.pi, increment, 0.) == ranges


def test_a_partial_scan_fills_the_uncovered_side_with_inf():
    ranges = [1., 2., 3., 4.]
    out = rotated_ranges(ranges, -.2, .1, .1)
    assert out == [math.inf, 1., 2., 3.]
