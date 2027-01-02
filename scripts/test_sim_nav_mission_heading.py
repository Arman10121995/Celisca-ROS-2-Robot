"""Goal B heading for robots whose final heading is not scored (scripts/sim_nav_mission.py)."""
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
pytest.importorskip("scipy")
mission = pytest.importorskip("sim_nav_mission")


def _grid():
    data = np.zeros((40, 40), dtype=np.int16)
    data[:2, :] = 100                                   # a wall along y in [0, 0.1) m
    info = types.SimpleNamespace(height=40, width=40, resolution=.05,
                                 origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0., y=0.)))
    return types.SimpleNamespace(data=data.flatten().tolist(), info=info)


def test_goal_heading_runs_along_the_wall_nearest_the_approach():
    goal = dict(x=1.0, y=.45)
    # Approaching from above, heading straight into the wall (-90 deg).
    yaw = mission.along_obstacle_heading(_grid(), goal, -math.pi/2+.3)
    assert abs(math.sin(yaw)) < 1e-6 and math.cos(yaw) > 0      # along +x, the side the approach leans to
    yaw = mission.along_obstacle_heading(_grid(), goal, -math.pi/2-.3)
    assert abs(math.sin(yaw)) < 1e-6 and math.cos(yaw) < 0


def test_goal_heading_falls_back_to_the_approach_off_the_map():
    assert mission.along_obstacle_heading(_grid(), dict(x=9., y=9.), .7) == .7


def test_body_room_is_measured_from_the_rectangle_at_its_best_heading():
    # Along the wall (last wall cell centre at y = 0.075): 0.45 - 0.25 - 0.10.
    assert mission.body_room(_grid(), 1.0, .45, (1.1, .5)) == pytest.approx(.10, abs=1e-6)
    assert mission.body_room(_grid(), 1.0, .25, (1.1, .5)) < 0
    grid = _grid()
    data = np.asarray(grid.data).reshape(40, 40)
    data[:, 28:30] = 100                                # a second wall: 1.1 m no longer fits in the corner
    grid.data = data.flatten().tolist()
    assert mission.body_room(grid, 1.0, .45, (1.1, .5)) < .05


def test_goal_b_holds_the_body():
    data = np.zeros((160, 160), dtype=np.int16)
    data[60:64, 40:120] = 100
    info = types.SimpleNamespace(height=160, width=160, resolution=.05,
                                 origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0., y=0.)))
    grid = types.SimpleNamespace(data=data.flatten().tolist(), info=info)
    for seed in range(5):
        _, goal, problem = mission.choose_goals(
            grid, (4., 1.), .25, np.random.default_rng(seed), (1.1, .5))
        assert problem is None and .05 < goal['body_room_m'] <= .30
        assert mission.body_room(grid, goal['x'], goal['y'], (1.1, .5)) == pytest.approx(goal['body_room_m'])


def test_scored_body_goal_uses_the_feasible_axis_in_either_direction():
    room, axis = mission.body_pose_room(_grid(), 1., .45, (1.1, .5))
    assert room == pytest.approx(.10)
    assert axis == pytest.approx(0.)
    assert mission.body_goal_heading(axis, -1.3) == pytest.approx(0.)
    assert abs(mission.body_goal_heading(axis, -1.9)) == pytest.approx(math.pi)
    # Fetch approaches a vertical wall at 129 degrees.
    assert mission.body_goal_heading(math.pi/2, math.radians(129)) == pytest.approx(math.pi/2)
