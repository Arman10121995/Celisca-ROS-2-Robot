"""The robot is its own named free joint, not a loose world body that precedes it (R11 payload scenes)."""
from types import SimpleNamespace

import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("rclpy")

from robot_lab_mujoco.mujoco_spawner import MuJoCoSpawner  # noqa: E402

# World first (as _merge_mjcf orders it): a loose payload, then the wrapped robot.
XML = """<mujoco><worldbody>
  <body name="payload" pos="0 0 1"><freejoint/><geom type="box" size=".1 .1 .1"/></body>
  <body name="molar_hri_base"><freejoint name="molar_hri_freejoint"/><geom type="box" size=".2 .2 .1"/>
    <body name="wheel"><joint name="drive_left_joint" type="hinge"/><geom type="sphere" size=".05"/></body></body>
</worldbody></mujoco>"""


def spawner(robot_name):
    params = dict(robot_name=robot_name, left_wheel_joint='drive_left_joint', right_wheel_joint='drive_right_joint')
    return SimpleNamespace(_model=mujoco.MjModel.from_xml_string(XML), _lw_name='', _rw_name='',
                           get_parameter=lambda name: SimpleNamespace(value=params[name]),
                           get_logger=lambda: SimpleNamespace(info=lambda *_: None))


def test_named_robot_free_joint_wins_over_an_earlier_world_body():
    s = spawner('molar_hri')
    MuJoCoSpawner._find_body_and_joints(s)
    assert mujoco.mj_id2name(s._model, mujoco.mjtObj.mjOBJ_BODY, s._body_id) == 'molar_hri_base'
    assert s._free_joint_qpos_adr == 7                      # after the payload's 7 free-joint qpos
    assert s._joint_names == ['drive_left_joint'] and s._lw_qpos_adr == 14


def test_without_a_matching_name_the_first_free_joint_is_used():
    s = spawner('other')
    MuJoCoSpawner._find_body_and_joints(s)
    assert mujoco.mj_id2name(s._model, mujoco.mjtObj.mjOBJ_BODY, s._body_id) == 'payload'


def test_a_urdf_anchored_to_world_keeps_its_weld():
    from robot_lab_utils.urdf_base import fixed_to_world as _urdf_fixed_to_world
    arm = """<robot name="a"><link name="world"/><link name="base"/><link name="l1"/>
      <joint name="anchor" type="fixed"><parent link="world"/><child link="base"/></joint>
      <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/></joint></robot>"""
    rover = """<robot name="r"><link name="base_link"/><link name="wheel"/>
      <joint name="w" type="continuous"><parent link="base_link"/><child link="wheel"/></joint></robot>"""
    loose = arm.replace('type="fixed"', 'type="floating"')
    assert _urdf_fixed_to_world(arm)
    assert not _urdf_fixed_to_world(rover) and not _urdf_fixed_to_world(loose)


def test_a_welded_robot_takes_no_free_joint():
    s = spawner('molar_hri')
    s._fixed_base = True
    MuJoCoSpawner._find_body_and_joints(s)
    assert s._body_id == 0 and s._free_joint_qpos_adr == -1


ROVER = """<robot name="r"><link name="base_footprint"/>
  <link name="hubcap"><collision><geometry><box size=".1 .02 .1"/></geometry></collision></link>
  <joint name="h" type="fixed"><parent link="wheel"/><child link="hubcap"/></joint>
  <link name="base_link"><inertial><origin xyz="0.02 0 0"/><mass value="3"/>
    <inertia ixx=".02" iyy=".02" izz=".04" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><box size=".3 .3 .1"/></geometry></collision></link>
  <link name="tray"><inertial><mass value="1"/>
    <inertia ixx=".01" iyy=".01" izz=".01" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <link name="wheel"><inertial><mass value=".5"/>
    <inertia ixx=".001" iyy=".001" izz=".001" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><sphere radius=".05"/></geometry></collision></link>
  <joint name="b" type="fixed"><parent link="base_footprint"/><child link="base_link"/><origin xyz="0 0 .1"/></joint>
  <joint name="t" type="fixed"><parent link="base_link"/><child link="tray"/><origin xyz="0 0 .1"/></joint>
  <joint name="w" type="continuous"><parent link="base_link"/><child link="wheel"/><axis xyz="0 1 0"/></joint></robot>"""


def test_a_floating_base_weighs_what_its_welded_links_author():
    """An empty base_footprint root weighed what its shapes would at water density (oomwoo 9.75 kg for 3.58, P9)."""
    from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf

    def base(**options):
        model = mujoco.MjModel.from_xml_string(_build_mjcf_from_urdf(ROVER, {}, robot_name='rover', **options))
        return model, model.body('rover_base')
    model, body = base()
    assert body.mass[0] == pytest.approx(4.) and sum(model.body_mass) == pytest.approx(4.5, abs=2e-4)
    assert body.ipos == pytest.approx([.015, 0., .125])
    legacy, body = base(preserve_fixed_root=False)
    assert body.mass[0] == pytest.approx(9.)                   # .3 x .3 x .1 m at 1000 kg/m3
    assert sum(legacy.body_mass) == pytest.approx(9.+.5+.2)    # the hubcap likewise
