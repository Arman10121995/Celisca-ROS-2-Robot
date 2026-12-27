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


def _path(*points):
    return SimpleNamespace(poses=[SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)))
                                  for x, y in points])


def _hill_beyond(y_max):
    return SimpleNamespace(obstruction=lambda a, b, radius: 'hill terrain grade' if max(a[1], b[1]) > y_max else None)


def _nav_node(node):
    node.mobile = dict(back_off=.6, approach_run=.7, base_radius=.3, carry_radius=.3)
    node.base_pose, node.drive_obstacles, node.drive_terrain = (0., 0., 0., 0.), [], [_hill_beyond(2.)]
    node._pick_standoff = lambda task: (.8, 1.5, 0.)
    node.finished = []
    node._finish = lambda outcome, message: node.finished.append((outcome, message))
    node._next_phase = lambda task: node.finished.append('next')
    return node


def test_a_nav2_path_is_checked_along_its_whole_length(node):
    _nav_node(node)
    assert node._path_obstruction(_path((0, 0), (0, 1), (1, 1))) is None
    assert node._path_obstruction(_path((0, 0), (0, 1), (0, 2.5), (0, 1))) == 'hill terrain grade'
    # One pose is still a place the base would stand on.
    assert node._path_obstruction(_path((0, 2.5))) == 'hill terrain grade'


@pytest.mark.parametrize('second, expected', [
    (_path((0, 1), (1, 1)), 'next'),
    (_path((0, 1), (0, 3)), ('failed', 'Not started: the Nav2 path of carry crosses hill terrain grade')),
    (_path(), ('failed', 'Not started: Nav2 found no path for carry'))])
def test_both_nav2_paths_are_checked_before_the_base_moves(node, second, expected):
    _nav_node(node)
    answers, asked = [_path((0, 0), (.1, 1.5)), second], []

    def ask(start, target):
        asked.append((start, target))
        path = answers[len(asked) - 1]
        result = SimpleNamespace(status=4 if path.poses else 6, result=SimpleNamespace(path=path))
        done = SimpleNamespace(done=lambda: True, result=lambda: result)
        return SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(
            accepted=True, get_result_async=lambda: done))
    node._ask_path = ask
    task = dict(transit='nav2', plan=dict(place_base=[.4, 3.5, math.pi / 2]), drive_obstacles=[], log=[])
    node.drive_terrain = []     # the docking legs are _route's business
    phase = dict(name='check_ground', started=0., legs=node._nav2_legs(task))
    node.drive_terrain = [_hill_beyond(2.)]
    for _ in range(4):
        if not node.finished:
            node._check_ground(task, phase)
    assert node.finished == [expected]
    assert [target['name'] for _start, target in asked] == ['to_object', 'carry']
    assert asked[1][0][:2] == pytest.approx((.2, 1.5))      # the carry starts at the end of the back-off


def test_a_replanned_path_over_steep_ground_ends_the_leg(node):
    _nav_node(node)
    running = SimpleNamespace(done=lambda: False)
    nav = dict(sent=0., future=running, result=None)
    node.amcl_pose = None
    phase = dict(name='to_object', nav_goal=nav)
    target = dict(x=0., y=0., yaw=0.)
    node.nav_plan = _path((0, 0), (0, 1))
    node._nav2_leg({}, phase, target)
    assert not node.finished
    node.nav_plan = _path((0, 0), (0, 3))
    node._nav2_leg({}, phase, target)
    assert node.finished == [('failed', 'to_object: the Nav2 path crosses hill terrain grade')]
    assert phase['nav_goal'] is nav     # _finish cancels it


def test_a_joint_resting_a_hair_past_its_stop_is_planned_from_the_stop(node):
    within = type(node)._plan_grasp_alignment.__globals__['_within_limits']
    limits = {'wrist': (-2.8973, 2.8973), 'elbow': (-3.0718, -.0698)}
    assert within({'wrist': 2.8973000643, 'elbow': -1.2}, limits) == {'wrist': 2.8973, 'elbow': -1.2}
    with pytest.raises(ValueError, match='wrist measures 2.9173'):
        within({'wrist': 2.9173, 'elbow': -1.2}, limits)
