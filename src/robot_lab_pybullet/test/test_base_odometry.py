"""Odometry of a base whose centre of mass is not at its link frame (V13, 2026-12-26).

PyBullet reports the velocity of the base's centre of mass. Published as
base_link's, it gave a robot spinning in place a sideways speed, which the
odometry filter integrated into a false translation.
"""
import math
from types import SimpleNamespace

import pytest

p = pytest.importorskip('pybullet')
pytest.importorskip('rclpy')
from robot_lab_pybullet.pybullet_spawner import PyBulletSpawner  # noqa: E402

_URDF = """<robot name="offset"><link name="base_link">
<inertial><origin xyz="-0.09 0.03 0.1" rpy="0.2 0 0.4"/><mass value="10"/>
<inertia ixx="0.2" iyy="0.3" izz="0.4" ixy="0" ixz="0" iyz="0"/></inertial>
<collision><geometry><box size="0.3 0.3 0.1"/></geometry></collision></link></robot>"""


@pytest.fixture
def spawner(tmp_path):
    urdf = tmp_path / 'offset.urdf'
    urdf.write_text(_URDF)
    assert p.connect(p.DIRECT) == 0  # the spawner uses the default client
    try:
        robot = p.loadURDF(str(urdf), flags=p.URDF_USE_INERTIA_FROM_FILE)
        yield SimpleNamespace(_robot_id=robot, _base_inertial_offset=None)
    finally:
        p.disconnect()


def _place(spawner, link_pose, link_velocity, rate):
    """Give the link frame a pose and the body the matching centre-of-mass velocity."""
    info = p.getDynamicsInfo(spawner._robot_id, -1)
    com, orientation = p.multiplyTransforms(*link_pose, info[3], info[4])
    p.resetBasePositionAndOrientation(spawner._robot_id, com, orientation)
    x, y = com[0] - link_pose[0][0], com[1] - link_pose[0][1]
    p.resetBaseVelocity(spawner._robot_id, [link_velocity[0] - rate * y, link_velocity[1] + rate * x, 0],
                        [0, 0, rate])


@pytest.mark.parametrize('yaw', [0.0, 1.1])
def test_spin_in_place_has_no_linear_velocity(spawner, yaw):
    pose = ([1.0, 2.0, 0.5], p.getQuaternionFromEuler([0, 0, yaw]))
    _place(spawner, pose, [0, 0], 0.4)
    position, orientation, linear, angular = PyBulletSpawner._base_link_state(spawner)
    assert position == pytest.approx(pose[0], abs=1e-6)
    assert orientation == pytest.approx(pose[1], abs=1e-6)
    assert linear == pytest.approx([0, 0, 0], abs=1e-6)
    assert angular == pytest.approx([0, 0, 0.4], abs=1e-6)


def test_driving_speed_is_in_the_body_frame(spawner):
    pose = ([0, 0, 0.5], p.getQuaternionFromEuler([0, 0, 1.1]))
    _place(spawner, pose, [0.3 * math.cos(1.1), 0.3 * math.sin(1.1)], -0.5)
    _, _, linear, angular = PyBulletSpawner._base_link_state(spawner)
    assert linear == pytest.approx([0.3, 0, 0], abs=1e-6)
    assert angular == pytest.approx([0, 0, -0.5], abs=1e-6)
