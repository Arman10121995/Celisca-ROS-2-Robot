"""Loaded driving on uneven ground: base tilt is not object motion, and steep ground is refused before the pick."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def node():
    pytest.importorskip('rclpy')
    path = Path(__file__).resolve().parents[1]/'scripts/urdf_pick_place.py'
    spec = importlib.util.spec_from_file_location('urdf_pick_place', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return object.__new__(module.PickPlace)


def _rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (f(a) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


@pytest.mark.parametrize('roll, pitch, yaw', [(0, 0, .4), (.05, 0, 1.2), (0, -.06, -2.), (.04, .05, 2.9)])
def test_a_held_object_keeps_its_place_in_a_tilted_base(node, roll, pitch, yaw):
    held, rotation, origin = np.array([.1, -.5, .8]), _rotation(roll, pitch, yaw), np.array([1., 2., .02])
    node.base_pose = (*origin, yaw)
    node.base_up = tuple(rotation[2])
    assert node._in_tilted_base(origin + rotation @ held) == pytest.approx(held)


def test_odometry_supplies_the_base_tilt(node):
    pitch = .05
    zero = SimpleNamespace(x=0., y=0., z=0.)
    node.base_frame, node.odom_history = 'base_link', []
    node._on_odom(SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)), child_frame_id='',
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=zero, orientation=SimpleNamespace(x=0., y=math.sin(pitch / 2), z=0., w=math.cos(pitch / 2)))),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=zero, angular=zero))))
    assert node.base_up == pytest.approx(tuple(_rotation(0, pitch, 0)[2]))


@pytest.mark.parametrize('reason', [None, 'terrain grade'])
def test_the_loaded_route_is_checked_before_the_pick(node, reason):
    asked = []
    node.mobile = dict(back_off=.6, approach_run=.7, base_radius=.3, carry_radius=.3)
    node.base_pose, node.drive_obstacles = (0., 0., 0., 0.), []
    node.drive_terrain = [SimpleNamespace(obstruction=lambda a, b, radius: asked.append((a, b)) or reason)]
    node._pick_standoff = lambda task: (.8, 0., 0.)
    node._place_standoff = lambda task, xy: ((.4, 3.5, math.pi / 2), (.4, 4.05))
    task = dict(transit='straight', plan={}, drive_obstacles=[])
    if reason:
        with pytest.raises(ValueError, match='terrain grade'):
            node._plan_stops(task)
    else:
        node._plan_stops(task)
        assert asked[0][0] == pytest.approx((.8, 0.)) and asked[-1][1] == pytest.approx((.4, 3.5))
