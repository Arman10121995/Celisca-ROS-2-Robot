"""A ready Isaac runtime that never steps is reported, not waited on silently.

Twice in 387 recorded launches (2026-10-19, 2026-12-06) the runtime reported
ready and then sent no physics state; the stack waited 600 s for odometry.
"""
import math

import pytest

spawner = pytest.importorskip('robot_lab_isaac.isaac_spawner')


def test_no_stall_before_ready_or_while_stepping():
    assert spawner.runtime_stall_seconds(None, -math.inf, 1000.0) is None
    assert spawner.runtime_stall_seconds(100.0, 125.0, 150.0) is None   # stepping


def test_ready_without_a_state_is_a_stall_after_the_limit():
    assert spawner.runtime_stall_seconds(100.0, -math.inf, 129.0) is None
    assert spawner.runtime_stall_seconds(100.0, -math.inf, 131.0) == pytest.approx(31.0)


def test_a_runtime_that_stops_stepping_is_a_stall():
    assert spawner.runtime_stall_seconds(100.0, 200.0, 240.0) == pytest.approx(40.0)
    assert spawner.RUNTIME_STALL_S == 30.0
