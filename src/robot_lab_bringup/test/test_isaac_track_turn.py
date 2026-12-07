"""The Isaac track plant's turn loop reads the hull's own yaw rate (R10.7, 2026-12-07).

PhysX surface velocity cannot turn the hull at the commanded rate with
isotropic belt friction, so the spawner closes the belts' turn on the body
yaw rate from the simulator state (a gyro reading, as the skid-steer drive).
"""
import math

import pytest

pytest.importorskip('rclpy')
from robot_lab_isaac.isaac_spawner import IsaacSpawner  # noqa: E402


def test_flat_hull_yaw_rate_is_the_world_z_rate():
    assert IsaacSpawner._body_yaw_rate(dict(ang=[0.1, -0.2, 0.4], orn=[0., 0., 0.3, math.sqrt(1 - .09)])) \
        == pytest.approx(0.4)


def test_pitched_hull_yaw_rate_is_about_its_own_z_axis():
    pitch = 0.5
    orn = [0., math.sin(pitch / 2), 0., math.cos(pitch / 2)]           # ROS (x, y, z, w)
    world = [math.sin(pitch) * 0.3, 0., math.cos(pitch) * 0.3]           # 0.3 rad/s about the body z axis
    assert IsaacSpawner._body_yaw_rate(dict(ang=world, orn=orn)) == pytest.approx(0.3)


def test_missing_state_gives_no_rate():
    assert IsaacSpawner._body_yaw_rate({}) is None
