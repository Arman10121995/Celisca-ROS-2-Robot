"""Pick-and-place planning with the UMI gripper on the Franka FER (R5.7)."""
from pathlib import Path

import pytest

mujoco = pytest.importorskip("mujoco")

from robot_lab_mujoco.arm_pick_place import ArmScene, ArmSpec, Box, plan_pick_place  # noqa: E402

WORLD = Path(__file__).resolve().parents[2] / 'robot_lab_maps/maps/arm_pick_place_lab/worlds/arm_pick_place_lab.world'
FINGERS = ('left_finger_joint', 'right_finger_joint')


@pytest.fixture(scope='module')
def scene():
    try:
        from robot_lab_utils.installed_assets import installed_profiles
        profile = installed_profiles('robots')['asset_umi_fer']
        from robot_lab_adapter.legged_training import _package_map
        from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
        from robot_lab_utils.sdf_world import extract_dynamic_bodies, extract_static_shapes
        urdf = Path(profile['xacro']).read_text()
    except Exception:  # noqa: BLE001
        pytest.skip('the provisioned UMI FER and installed packages are needed')
    shapes, _ = extract_static_shapes(str(WORLD), lambda uri, base: '', exclude_dynamic=True)
    obstacles = [Box(s['model'], s['position'], s['orientation'], s['size']) for s in shapes if s['type'] == 'box']
    body = extract_dynamic_bodies(str(WORLD))[0]
    obj = Box(body['name'], body['position'], body['orientation'], body['shape']['size'])
    spec = ArmSpec.from_config(profile['pick_place'])
    return ArmScene(_build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='umi'), spec, obstacles, obj), profile, obj


def test_home_is_free_of_self_contact_over_the_whole_stroke(scene):
    arm, profile, _ = scene
    home = {n: profile['articulation']['home'][n] for n in arm.spec.arm_joints}
    for travel in (0., .0215, .0417):
        arm.set_joints(dict(home, **{n: travel for n in FINGERS}))
        assert arm.collisions(allow_fingers=False) == []


def test_open_pads_go_round_the_cube_without_touching_it(scene):
    arm, profile, obj = scene
    home = {n: profile['articulation']['home'][n] for n in arm.spec.arm_joints}
    plan = plan_pick_place(arm, home, obj, arm.obstacles['place_table'], seeds=[home])
    grasp = next(s for s in plan['stages'] if s['stage'] == 'down_to_grasp')['waypoints'][-1]
    arm.set_joints(dict(grasp, **{n: 0. for n in FINGERS}))
    assert arm.collisions(allow_fingers=False) == []
