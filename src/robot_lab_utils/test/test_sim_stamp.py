"""Simulated clock stamps lie on the whole nanosecond, so a timer on the same grid fires every time."""
import pytest

from robot_lab_utils.ros_frames import sim_stamp


@pytest.mark.parametrize('period_ns', [5_000_000, 20_000_000])
def test_stamps_are_rounded_to_the_grid(period_ns):
    for tick in range(20000):
        stamp = sim_stamp(tick * (period_ns / 1e9))
        assert stamp.sec * 10**9 + stamp.nanosec == tick * period_ns


def test_a_stamp_just_below_a_second_carries_over():
    stamp = sim_stamp(2.9999999999)
    assert (stamp.sec, stamp.nanosec) == (3, 0)
