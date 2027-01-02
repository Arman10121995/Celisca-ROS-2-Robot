"""The native MuJoCo plant touches mesh worlds (2027-01-02).

MuJoCo's attach drops the flexes of the attached world, so native robots
walked through mesh walls and fell through raised mesh floors.
"""
import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')
rclpy = pytest.importorskip('rclpy')
pytest.importorskip('shapely')
from robot_lab_mujoco.mujoco_spawner import _stage_world_meshes  # noqa: E402
from robot_lab_mujoco.native_asset_display import NativeAssetDisplay  # noqa: E402
from robot_lab_mujoco.world_collision import add_box_twins, attach_world  # noqa: E402
from robot_lab_utils.native_control_kinematics import WORLD_MESH_BIT, is_physical  # noqa: E402
from robot_lab_utils.native_footprint import collision_footprint  # noqa: E402
from robot_lab_utils.native_mjcf_assets import export_display_urdf  # noqa: E402
from robot_lab_utils.native_planning_description import compiled_arm_sha256  # noqa: E402

# A floor 4 m wide at z = 0.5 m, of two triangles.
_FLOOR = 'v -2 -2 .5\nv 2 -2 .5\nv 2 2 .5\nv -2 2 .5\nf 1 2 3\nf 1 3 4\n'
_ROBOT = '''<mujoco><worldbody><body name="base" pos="0.03 0.07 {z}"><freejoint name="base_free"/>
  <geom name="hull" {shape} mass="2" {masks}/>
  <body name="arm" pos="0 0 .2"><joint name="elbow"/><geom name="link" type="capsule" size=".02 .05" mass=".1"/></body>
  </body></worldbody></mujoco>'''
_BOX, _BALL = 'type="box" size=".1 .1 .1"', 'type="sphere" size=".1"'


def _world(tmp_path):
    (tmp_path / 'floor.obj').write_text(_FLOOR)
    path = tmp_path / 'world.xml'
    path.write_text('''<mujoco><asset><mesh name="floor" file="floor.obj" inertia="shell"/></asset>
      <worldbody><geom name="ground" type="plane" size="5 5 .1"/><geom type="mesh" mesh="floor"/></worldbody></mujoco>''')
    return path


def _scene(tmp_path, robot):
    """Robot in the staged world, and how many boxes got a twin."""
    spec = mujoco.MjSpec.from_string(robot)
    text = _world(tmp_path).read_text().replace('file="', 'file="%s/' % tmp_path)
    assert attach_world(spec, mujoco.MjSpec.from_string(_stage_world_meshes(text)), 'environment_') == 1
    twins = add_box_twins(spec)
    return spec.compile(), twins


def _height(model, seconds=1.):
    data = mujoco.MjData(model)
    for _ in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return data.body('base').xpos[2]


@pytest.mark.parametrize('shape', [_BOX, _BALL])
def test_the_native_plant_rests_on_a_raised_mesh_floor(tmp_path, shape):
    robot = tmp_path / 'robot.xml'
    robot.write_text(_ROBOT.format(z=.65, shape=shape, masks=''))
    description = tmp_path / 'display.urdf'
    export_display_urdf(mujoco.MjModel.from_xml_path(str(robot)), description)
    rclpy.init(args=['--ros-args', '-p', 'native_mjcf:=' + str(robot), '-p', 'model:=' + str(description),
                     '-p', 'world_xml:=' + str(_world(tmp_path)), '-p', 'gui:=false'])
    node = None
    try:
        node = NativeAssetDisplay()
        assert _height(node.model) == pytest.approx(.6, abs=.005)
    finally:
        if node:
            node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('shape', [_BOX, _BALL])
@pytest.mark.parametrize('masks', ['contype="1" conaffinity="0"', 'contype="0" conaffinity="1"',
                                   'contype="1" conaffinity="2"'])
@pytest.mark.parametrize('start, rest', [(.65, .6), (.15, .1)])
def test_every_contact_mask_of_a_native_model_touches_floor_and_plane(tmp_path, shape, masks, start, rest):
    model, twins = _scene(tmp_path, _ROBOT.format(z=start, shape=shape, masks=masks))
    assert twins == (shape == _BOX)
    assert _height(model) == pytest.approx(rest, abs=.005)


def test_the_world_does_not_collide_with_itself(tmp_path):
    model, _ = _scene(tmp_path, _ROBOT.format(z=3., shape=_BALL, masks=''))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0


def test_twins_are_no_shapes_of_the_robot(tmp_path):
    text = _ROBOT.format(z=.65, shape=_BOX, masks='')
    plain = mujoco.MjModel.from_xml_string(text)
    model, twins = _scene(tmp_path, text)
    assert twins == 1
    physical = [model.geom(g).name for g in range(model.ngeom) if model.geom_bodyid[g] and is_physical(model, g)]
    assert physical == ['hull', 'link']
    assert model.geom('link').contype[0] == 1 | WORLD_MESH_BIT
    counts = plain.nbody, plain.njnt, plain.nu
    assert compiled_arm_sha256(model, *counts) == compiled_arm_sha256(plain, *counts)
    prints = []
    for each in (plain, model):
        data = mujoco.MjData(each)
        mujoco.mj_forward(each, data)
        prints.append(collision_footprint(each, data, 1, plain.nbody))
    np.testing.assert_equal(prints[1], prints[0])
