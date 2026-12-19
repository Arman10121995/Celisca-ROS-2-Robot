"""Side-reaching arms in the mobile pick-and-place node (Stretch 3, R5.9)."""
import importlib.util
import math
from pathlib import Path

import pytest


@pytest.fixture
def pick_place():
    pytest.importorskip('rclpy')
    path = Path(__file__).resolve().parents[1]/'scripts/urdf_pick_place.py'
    spec = importlib.util.spec_from_file_location('urdf_pick_place', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_default_mount_keeps_the_forward_standoff(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.mobile = {}
    assert node._mounted((1., 2., .3)) == pytest.approx((1., 2., .3))


def test_side_mount_docks_the_base_parallel_to_the_edge(pick_place):
    """The reach frame faces +x at (1.0, 0): a -y arm at base x = -0.02 turns the base to +y."""
    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'arm_mount': [-.02, 0., -math.pi/2]}
    x, y, yaw = node._mounted((1., 0., 0.))
    assert yaw == pytest.approx(math.pi/2)
    # The arm plane (base x = -0.02) passes through the reach frame.
    assert (x, y) == pytest.approx((1., .02))
    arm_origin = (x + math.cos(yaw)*-.02, y + math.sin(yaw)*-.02)
    assert arm_origin == pytest.approx((1., 0.))

