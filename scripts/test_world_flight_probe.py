"""Goal choice and verdict of the world flights."""
from pathlib import Path
import sys

import pytest

pytest.importorskip('ament_index_python')
pytest.importorskip('trimesh')
sys.path.insert(0, str(Path(__file__).resolve().parent))
import world_flight_probe as probe  # noqa: E402

GOAL = dict(x=4., y=0., floor=0.)


def _box(name, x, y, z, sx, sy, sz):
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="link">'
            f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
            '</link></model>')


def _scene(tmp_path, *boxes):
    from robot_lab_utils.aerial_planning import StaticScene
    world = tmp_path / 'room.world'
    world.write_text('<sdf version="1.6"><world name="room">' + _box('floor', 0, 0, -.5, 20, 20, 1.)
                     + ''.join(boxes) + '</world></sdf>')
    return StaticScene(world)


def test_goal_behind_an_obstacle_is_preferred(tmp_path):
    row = probe.choose(_scene(tmp_path, _box('wall', 0, 3, 1.5, 1., .2, 3.)), 0., 0., 0.)
    assert (row['distance'], row['heading'], row['direct']) == (6., 90, False)


def test_goal_needs_a_level_floor(tmp_path):
    steps = [_box(f's{k}', x, y, .05, 3., 3., .1) for k, (x, y) in enumerate(((6, 0), (4.2, 4.2), (0, 6)))]
    row = probe.choose(_scene(tmp_path, *steps), 0., 0., 0.)
    assert (row['distance'], row['heading']) == (6., 135)


def test_a_low_ceiling_leaves_no_start(tmp_path):
    assert 'no room' in probe.choose(_scene(tmp_path, _box('roof', 0, 0, 2., 4., 4., .1)), 0., 0., 0.)['error']


class _Wall:
    def clearance(self, point):
        return 5. - point[0]


def _verdict(x=4., z=.24, tilt=0., farthest=4., **result):
    air = [(k * .05, farthest * min(1., k / 100), 0., 1.5, 0., 0., 0.) for k in range(200)]
    marks = dict(airborne=0., reached=8., land=9., landed=10.)
    return probe.judge(dict(dict(marks_s=marks), **result), air + [(10., x, 0., z, tilt, 0., 0.)], _Wall(), GOAL)['passed']


def test_verdict_follows_each_rule():
    assert _verdict()
    assert not _verdict(x=4.6)
    assert not _verdict(z=.3)
    assert not _verdict(tilt=.1)
    assert not _verdict(farthest=4.7)
    assert not _verdict(error='landed was not reached')
    assert not _verdict(marks_s=dict(airborne=0.))
