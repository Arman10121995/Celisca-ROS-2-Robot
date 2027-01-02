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


def test_concave_mesh_body_straddles_a_post_with_its_parts(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_LAB_RUNTIME_ROOT', str(tmp_path / 'unused'))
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
    assert not (tmp_path / 'unused').exists()                     # stored parts need no cache folder
    assert _drop(parts) == pytest.approx(.010, abs=.003)          # on the floor, the post inside the notch
    assert _drop([shape]) > .015                                  # one hull rests on the post


def test_offset_centre_of_mass_is_simulated_but_poses_are_of_the_model_frame():
    from types import SimpleNamespace

    from robot_lab_utils.sdf_world import extract_dynamic_bodies
    world = os.path.join(_ARCH, '..', '..', 'arm_pick_place_offset', 'worlds', 'arm_pick_place_offset.world')
    body, = extract_dynamic_bodies(world)
    turn = p.getQuaternionFromEuler((0., 0., .7))
    body.update(position=[.2, .1, .022], orientation=[turn[3], *turn[:3]])
    client = p.connect(p.DIRECT)
    assert client == 0                                            # the spawner's physics client
    try:
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(1. / 500.)
        ground = p.createCollisionShape(p.GEOM_BOX, halfExtents=[1, 1, .05])
        p.createMultiBody(0, ground, basePosition=[0, 0, -.05])
        node = SimpleNamespace(_free_bodies={}, _free_bodies_pub=object(), get_logger=None,
                               _free_body_shape=PyBulletSpawner._free_body_shape)
        PyBulletSpawner._create_dynamic_body(node, body)
        uid = node._free_bodies['pickup_offset']
        assert p.getDynamicsInfo(uid, -1)[2] == pytest.approx(body['inertia'])
        position, orientation = PyBulletSpawner._free_body_pose(uid)
        assert position == pytest.approx([.2, .1, .022], abs=1e-6) and orientation == pytest.approx(turn, abs=1e-6)
        centre, _ = p.multiplyTransforms(position, orientation, body['com'], (0, 0, 0, 1))
        assert p.getBasePositionAndOrientation(uid)[0] == pytest.approx(centre, abs=1e-6)
        for _ in range(500):
            p.stepSimulation()
        # The colliders are where the model frame says: rays from above meet the post's and the foot's tops.
        position, orientation = PyBulletSpawner._free_body_pose(uid)
        assert position == pytest.approx([.2, .1, .022], abs=1e-3)
        for x, top in ((0., .087), (.07, .020)):
            (px, py, _), _ = p.multiplyTransforms(position, orientation, (x, 0., 0.), (0, 0, 0, 1))
            hit, = p.rayTest([px, py, 1.], [px, py, -.01])
            assert hit[0] == uid and hit[3][2] == pytest.approx(top, abs=2e-3)
    finally:
        p.disconnect(client)
