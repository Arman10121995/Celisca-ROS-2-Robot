"""A mission ends when the robot stays on the ground (scripts/sim_nav_mission.py)."""
import math
import sys
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
mission = pytest.importorskip("sim_nav_mission")


def _rolled(deg, yaw=0.7):
    """Roll about the body's x axis after a turn about the vertical."""
    r, y = math.radians(deg)/2, yaw/2
    return types.SimpleNamespace(x=math.sin(r)*math.cos(y), y=math.sin(r)*math.sin(y),
                                 z=math.cos(r)*math.sin(y), w=math.cos(r)*math.cos(y))


def test_tilt_does_not_depend_on_heading():
    for yaw in (0.0, 1.5, 3.0):
        assert mission.tilt_rad(_rolled(40, yaw)) == pytest.approx(math.radians(40))


def test_a_robot_that_stays_down_has_fallen():
    watch = mission.FallWatch()
    assert not watch.update(5.0, _rolled(25))
    assert not watch.update(6.0, _rolled(110))
    assert not watch.update(50.9, _rolled(110))
    assert watch.update(51.0, _rolled(110))


def test_getting_up_starts_the_clock_again():
    watch = mission.FallWatch()
    watch.update(0.0, _rolled(90))
    assert not watch.update(40.0, _rolled(10))
    assert not watch.update(41.0, _rolled(90))
    assert not watch.update(80.0, _rolled(90))
