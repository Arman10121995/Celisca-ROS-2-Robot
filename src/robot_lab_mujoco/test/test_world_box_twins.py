"""Box shapes touch static world meshes through a convex twin (MuJoCo bridge).

A box collides with a flex triangle only at its corners and edges within 1 mm
of the surface, so boxes fell through mesh floors and drove through mesh
walls (2027-01-02).
"""
import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')
pytest.importorskip('rclpy')
from robot_lab_mujoco.mujoco_spawner import _stage_world_meshes  # noqa: E402
from robot_lab_mujoco.world_collision import WORLD_FLEX_BIT, compile_world  # noqa: E402

# A floor 4 m wide and a wall at x = 1 m, each of two large triangles.
_ROOM = '''v -2 -2 0\nv 2 -2 0\nv 2 2 0\nv -2 2 0
v 1 -2 0\nv 1 2 0\nv 1 2 1\nv 1 -2 1
v 1.1 -2 0\nv 1.1 2 0\nv 1.1 2 1\nv 1.1 -2 1
f 1 2 3\nf 1 3 4\nf 5 7 6\nf 5 8 7\nf 9 10 11\nf 9 11 12
'''


def _scene(tmp_path, bodies, world='<geom type="mesh" mesh="room"/>'):
    (tmp_path / 'room.obj').write_text(_ROOM)
    return _stage_world_meshes(f'''<mujoco><option timestep="0.002"/>
      <asset><mesh name="room" file="{tmp_path / 'room.obj'}" inertia="shell"/></asset>
      <worldbody>{world}{bodies}</worldbody></mujoco>''')


def _box(name, pos, size='.1 .1 .1', extra=''):
    return (f'<body name="{name}" pos="{pos}"><freejoint name="{name}_free"/>'
            f'<geom name="{name}" type="box" size="{size}" mass="2" {extra}/></body>')


def _step(model, seconds, force=None):
    data = mujoco.MjData(model)
    for _ in range(int(seconds / model.opt.timestep)):
        if force is not None:
            data.xfrc_applied[1, 0] = force
        mujoco.mj_step(model, data)
    return data


def test_a_box_rests_on_a_mesh_floor_and_stops_at_a_mesh_wall(tmp_path):
    text = _scene(tmp_path, _box('box', '0.03 0.07 .15'))
    model, twins = compile_world(text)
    assert twins == 1
    data = _step(model, 1.)
    assert data.qpos[2] == pytest.approx(.1, abs=.005)
    data = _step(model, 2., force=40.)
    assert data.qpos[0] == pytest.approx(.9, abs=.01)


def test_the_twin_changes_neither_mass_nor_the_box(tmp_path):
    text = _scene(tmp_path, _box('box', '0 0 .5', '.1 .2 .05', 'pos=".1 0 .02" euler="0 30 0"'))
    plain = mujoco.MjModel.from_xml_string(text)
    model, _ = compile_world(text)
    for field in ('body_mass', 'body_inertia', 'body_ipos', 'body_iquat'):
        np.testing.assert_allclose(getattr(model, field), getattr(plain, field), atol=1e-12)
    box, twin = model.geom('box'), model.geom('box_twin_0')
    assert box.type[0] == mujoco.mjtGeom.mjGEOM_BOX
    assert twin.bodyid[0] == box.bodyid[0]
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    mesh = model.mesh('box_twin_0')
    vertices = model.mesh_vert[mesh.vertadr[0]:mesh.vertadr[0] + mesh.vertnum[0]]
    at = vertices @ data.geom('box_twin_0').xmat.reshape(3, 3).T + data.geom('box_twin_0').xpos
    local = (at - data.geom('box').xpos) @ data.geom('box').xmat.reshape(3, 3)
    np.testing.assert_allclose(np.abs(local), np.tile([.1, .2, .05], (8, 1)), atol=1e-6)


def test_boxes_keep_their_contacts_with_each_other_and_with_a_plane(tmp_path):
    bodies = _box('low', '0 0 .1') + _box('high', '0 0 .301')
    model, twins = compile_world(_scene(
        tmp_path, bodies, '<geom type="mesh" mesh="room" pos="0 0 -1"/><geom name="ground" type="plane" size="5 5 .1"/>'))
    assert twins == 2
    data = _step(model, 1.)
    assert data.body('low').xpos[2] == pytest.approx(.1, abs=.002)
    assert data.body('high').xpos[2] == pytest.approx(.3, abs=.004)
    touching = {frozenset(model.geom(int(g)).name for g in contact.geom) for contact in data.contact}
    assert touching == {frozenset(('low', 'ground')), frozenset(('low', 'high'))}


def test_other_shapes_still_touch_the_world_beside_a_box(tmp_path):
    ball = '<body name="ball" pos="-.5 0 .2"><freejoint/><geom type="sphere" size=".1" mass="1"/></body>'
    model, twins = compile_world(_scene(tmp_path, _box('box', '0.03 0 .15') + ball))
    assert twins == 1
    assert _step(model, 1.).body('ball').xpos[2] == pytest.approx(.1, abs=.005)


def test_scenes_without_boxes_or_world_meshes_are_unchanged(tmp_path):
    ball = '<body pos="0 0 .2"><freejoint/><geom type="sphere" size=".1"/></body>'
    for text in (_scene(tmp_path, ball),
                 _scene(tmp_path, _box('box', '0 0 .2'), '<geom type="plane" size="5 5 .1"/>')):
        model, twins = compile_world(text)
        plain = mujoco.MjModel.from_xml_string(text)
        assert twins == 0
        assert model.ngeom == plain.ngeom
        assert not np.any(model.geom_contype & WORLD_FLEX_BIT)
        np.testing.assert_array_equal(model.flex_contype, plain.flex_contype)
