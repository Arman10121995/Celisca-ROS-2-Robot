"""Closing a gripper without pad contacts: stopped fingers must first have moved (R5.7)."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def pick_place():
    pytest.importorskip('rclpy')
    path = Path(__file__).resolve().parents[1]/'scripts/urdf_pick_place.py'
    spec = importlib.util.spec_from_file_location('urdf_pick_place', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _settled_at(module, name, opening):
    """First time (s) the stage settles while the fingers follow ``opening(t)``."""
    node = object.__new__(module.PickPlace)
    node.spec = SimpleNamespace(pad_geoms={}, finger_joints=['finger'])
    node.task, node.state = {}, {}
    stage = dict(name=name, targets=[{}], finger_goal=dict(finger=0.))
    for i in range(60):
        t = i/10
        node.measured = lambda t=t: dict(finger=opening(t))
        node._settle_clock = lambda t=t: (t, 0.)
        if node._settled(stage):
            return t


def test_close_waits_for_fingers_that_start_late(pick_place):
    # Still open for 2 s, then closes on a 40 mm part (half gap 0.02 m).
    late = lambda t: max(.02, .04 - .025*max(0., t - 2.))
    assert _settled_at(pick_place, 'close', late) >= 2.8 + pick_place.FINGER_STILL_WINDOW - .1
    assert _settled_at(pick_place, 'lift', late) < 2.
    assert _settled_at(pick_place, 'close', lambda t: .04) is None
