"""Welded robots whose torso encloses their shoulders: the ABB YuMi (R5.7)."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

mujoco = pytest.importorskip("mujoco")

from robot_lab_mujoco.arm_pick_place import ArmScene, ArmSpec, Box, plan_pick_place  # noqa: E402
from robot_lab_mujoco.mujoco_spawner import (  # noqa: E402
    _exclude_fixed_base_contacts, _exclude_link_contacts, _place_fixed_base)

WORLD = Path(__file__).resolve().parents[2] / 'robot_lab_maps/maps/arm_pick_place_lab/worlds/arm_pick_place_lab.world'
# As the importer leaves a welded robot whose root joint has an offset.
ROBOT = """<mujoco><worldbody><frame pos="0 0 0.1">
  <geom type="box" size=".2 .2 .2"/>
  <body name="shoulder" pos=".1 0 0"><joint name="j" type="hinge" axis="0 0 1"/>
    <geom type="sphere" size=".05" mass="1"/></body>
</frame></worldbody></mujoco>"""


def contacts(mjcf):
    model = mujoco.MjModel.from_xml_string(mjcf)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return data.ncon, data.xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'shoulder')]


def test_a_robot_inside_a_frame_moves_to_its_spawn_pose():
    _count, position = contacts(_place_fixed_base(ROBOT, .5, -.2, .3, 0.))
    assert position == pytest.approx([.6, -.2, .4])


@pytest.mark.parametrize('spawn', [(0., 0., 0., 0.), (.5, -.2, .3, 1.)])
def test_named_links_stop_colliding_with_the_base_only(spawn):
    placed = _place_fixed_base(ROBOT, *spawn)
    before, position = contacts(placed)
    after, unmoved = contacts(_exclude_fixed_base_contacts(placed, ['shoulder']))
    assert before > 0 and after == 0
    assert unmoved == pytest.approx(position)
    # The scenery is not part of the base.
    scene = ET.fromstring(_exclude_fixed_base_contacts(placed, ['shoulder']))
    ET.SubElement(scene.find('worldbody'), 'geom', type='sphere', size='.05', pos='%g %g %g' % tuple(position))
    assert contacts(ET.tostring(scene, encoding='unicode'))[0] > 0


def test_unknown_links_are_refused():
    assert _exclude_fixed_base_contacts(ROBOT, []) == ROBOT
    with pytest.raises(ValueError, match='unknown links'):
        _exclude_fixed_base_contacts(ROBOT, ['elbow'])


def test_a_free_base_is_refused():
    # The wrapper would nest the free joint, which MuJoCo only accepts at the top.
    free = '<mujoco><worldbody><body name="base"><freejoint/><geom size=".1"/></body></worldbody></mujoco>'
    with pytest.raises(ValueError, match='welded to the world'):
        _exclude_fixed_base_contacts(free, ['base'])


def test_named_pairs_of_links_stop_colliding_with_each_other():
    neck = ROBOT.replace('</frame>', """<body name="head" pos=".1 0 0"><joint type="hinge" axis="0 0 1"/>
      <geom type="sphere" size=".05" mass="1"/></body></frame>""")
    before = contacts(neck)[0]
    after = contacts(_exclude_link_contacts(neck, [['shoulder', 'head']]))[0]
    assert after == before - 1 and after > 0      # both still meet the base
    assert _exclude_link_contacts(neck, []) == neck
    with pytest.raises(ValueError, match='unknown links'):
        _exclude_link_contacts(neck, [['shoulder', 'elbow']])
    with pytest.raises(ValueError, match='two different links'):
        _exclude_link_contacts(neck, ['shoulder'])


def test_the_yumi_plans_between_both_tables_with_its_right_arm():
    try:
        from robot_lab_utils.installed_assets import installed_profiles
        profile = installed_profiles('robots')['asset_yumi']
        from robot_lab_adapter.legged_training import _package_map
        from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
        from robot_lab_utils.sdf_world import extract_dynamic_bodies, extract_static_shapes
        urdf = Path(profile['xacro']).read_text()
    except Exception:  # noqa: BLE001
        pytest.skip('the provisioned YuMi and installed packages are needed')
    robot = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='yumi')
    shapes, _ = extract_static_shapes(str(WORLD), lambda uri, base: '', exclude_dynamic=True)
    obstacles = [Box(s['model'], s['position'], s['orientation'], s['size']) for s in shapes if s['type'] == 'box']
    body = extract_dynamic_bodies(str(WORLD))[0]
    spec = ArmSpec.from_config(profile['pick_place'])
    home = profile['articulation']['home']
    start = {n: home[n] for n in spec.arm_joints}
    idle = {n: v for n, v in home.items() if n.endswith('_l') and n.startswith('yumi')}
    for side, target in ((-.25, 'place_table'), (.25, 'pickup_table')):
        cube = Box(body['name'], [.5, side, body['position'][2]], body['orientation'], body['shape']['size'])
        scene = ArmScene(robot, spec, obstacles, cube, base=(.07, .12, 0., 0.), held=idle)
        plan = plan_pick_place(scene, start, cube, scene.obstacles[target], seeds=[start])
        assert plan['place_centre'][:2] == pytest.approx([.5, -side])
