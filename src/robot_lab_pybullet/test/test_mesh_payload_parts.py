"""Loose-body mesh colliders on PyBullet (R5.7, 2026-12-07).

Bullet collides a dynamic mesh as its convex hull. The arch foot's convex
parts (the ones gen_mjcf_worlds.py stores beside the world for MuJoCo) let
it straddle a low post; one hull would rest on the post.
"""
import os
import shutil

import pytest

p = pytest.importorskip('pybullet')
pytest.importorskip('rclpy')
from robot_lab_pybullet.pybullet_spawner import PyBulletSpawner, _mesh_parts  # noqa: E402

_ARCH = os.path.join(os.path.dirname(__file__), '..', '..', 'robot_lab_maps', 'maps', 'arm_pick_place_compound_arch',
                     'worlds')


def _drop(shapes):
    client = p.connect(p.DIRECT)
    try:
        p.setGravity(0, 0, -9.81, physicsClientId=client)
        p.setTimeStep(1. / 500., physicsClientId=client)
        ground = p.createCollisionShape(p.GEOM_BOX, halfExtents=[1, 1, .05], physicsClientId=client)
        p.createMultiBody(0, ground, basePosition=[0, 0, -.05], physicsClientId=client)
        post = p.createCollisionShape(p.GEOM_BOX, halfExtents=[.015, .1, .004], physicsClientId=client)
        p.createMultiBody(0, post, basePosition=[0, 0, .004], physicsClientId=client)
        # Same as the spawner's free bodies (client 0 there, this client here).
        collision = PyBulletSpawner._free_body_shape(shapes, visual=False, client=client)
        body = p.createMultiBody(.05, collision, basePosition=[0, 0, .03], physicsClientId=client)
        for _ in range(1500):
            p.stepSimulation(physicsClientId=client)
        return p.getBasePositionAndOrientation(body, physicsClientId=client)[0][2]
    finally:
        p.disconnect(client)


def test_concave_mesh_body_straddles_a_post_with_its_parts(tmp_path):
    shutil.copy(os.path.join(_ARCH, 'arch_foot.obj'), tmp_path)
    for part in os.listdir(_ARCH):
        if part.startswith('arch_foot-') and part.endswith('.obj'):
            shutil.copy(os.path.join(_ARCH, part), tmp_path)
    world = tmp_path / 'w.world'
    world.write_text('<sdf/>')
    shape = dict(type='mesh', mesh=str(tmp_path / 'arch_foot.obj'), scale=[1., 1., 1.], position=[0., 0., 0.],
                 orientation=[1., 0., 0., 0.], size=[0., 0., 0.])
    parts = _mesh_parts([shape], str(world))
    assert len(parts) >= 3 and all(part['mesh'] != shape['mesh'] for part in parts)
    assert _drop(parts) == pytest.approx(.010, abs=.003)          # on the floor, the post inside the notch
    assert _drop([shape]) > .015                                  # one hull rests on the post
