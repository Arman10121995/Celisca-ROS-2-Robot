import math

import pytest

pytest.importorskip('rclpy')
from robot_lab_pybullet.pybullet_spawner import PLANE_SLAB_THICKNESS_M, plane_slab_centre


def test_slab_top_face_is_the_plane_surface():
    assert plane_slab_centre([1., 2., .3], [1., 0., 0., 0.]) == pytest.approx(
        [1., 2., .3 - PLANE_SLAB_THICKNESS_M / 2])
    # A wall plane facing +x (normal tilted 90 degrees about y) sits behind its surface.
    half = math.sqrt(.5)
    assert plane_slab_centre([0., 0., 1.], [half, 0., half, 0.]) == pytest.approx(
        [-PLANE_SLAB_THICKNESS_M / 2, 0., 1.])


def test_small_caster_rests_on_the_plane_and_rolls():
    """The former 1 cm slab centred on the plane put the floor 5 mm high (a
    5 mm sphere rested at 10 mm). Its caster clamp needed Bumperbot's full
    contact set and is covered by the simple_office drive check instead."""
    bullet = pytest.importorskip('pybullet')
    client = bullet.connect(bullet.DIRECT)
    try:
        bullet.setGravity(0, 0, -9.81, physicsClientId=client)
        slab = bullet.createCollisionShape(
            bullet.GEOM_BOX, halfExtents=[50., 50., PLANE_SLAB_THICKNESS_M / 2],
            physicsClientId=client)
        bullet.createMultiBody(0, slab, -1, plane_slab_centre([0., 0., 0.], [1., 0., 0., 0.]),
                               physicsClientId=client)
        ball = bullet.createCollisionShape(bullet.GEOM_SPHERE, radius=.005,
                                           physicsClientId=client)
        body = bullet.createMultiBody(.05, ball, -1, [0., 0., .006], physicsClientId=client)
        for _ in range(240):
            bullet.stepSimulation(physicsClientId=client)
        resting = bullet.getBasePositionAndOrientation(body, physicsClientId=client)[0]
        assert resting[2] == pytest.approx(.005, abs=.001)
        bullet.resetBaseVelocity(body, [.4, 0., 0.], physicsClientId=client)
        for _ in range(240):
            bullet.stepSimulation(physicsClientId=client)
        assert bullet.getBasePositionAndOrientation(body, physicsClientId=client)[0][0] > .1
    finally:
        bullet.disconnect(client)
