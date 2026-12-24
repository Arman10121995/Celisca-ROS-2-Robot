"""Pick-and-place planning for fingers on a linkage: the Robotiq 2F-85 on the Franka FER (R5.7)."""
import math
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robot_lab_mujoco.arm_pick_place import (  # noqa: E402
    ArmScene, ArmSpec, Box, _pad_reach, plan_pick_place)

WORLD = Path(__file__).resolve().parents[2] / 'robot_lab_maps/maps/arm_pick_place_lab/worlds/arm_pick_place_lab.world'
KNUCKLE = 'robotiq_85_left_knuckle_joint'
TIPS = ('robotiq_85_left_finger_tip_link', 'robotiq_85_right_finger_tip_link')


@pytest.fixture(scope='module')
def scene():
    try:
        from robot_lab_utils.installed_assets import installed_profiles
        from robot_lab_utils.urdf_articulation import grip_aperture_samples
        profile = installed_profiles('robots')['asset_robotiq_fer']
        from robot_lab_adapter.legged_training import _package_map
        from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
        from robot_lab_utils.sdf_world import extract_dynamic_bodies, extract_static_shapes
        urdf = Path(profile['xacro']).read_text()
    except Exception:  # noqa: BLE001
        pytest.skip('the provisioned Robotiq FER and installed packages are needed')
    shapes, _ = extract_static_shapes(str(WORLD), lambda uri, base: '', exclude_dynamic=True)
    obstacles = [Box(s['model'], s['position'], s['orientation'], s['size']) for s in shapes if s['type'] == 'box']
    body = extract_dynamic_bodies(str(WORLD))[0]
    obj = Box(body['name'], body['position'], body['orientation'], body['shape']['size'])
    spec = ArmSpec.from_config(profile['pick_place'])
    spec.aperture = grip_aperture_samples(profile['articulation'], KNUCKLE)
    return ArmScene(_build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='rq'), spec, obstacles, obj), profile


def test_pad_reach_is_validated_and_interpolated():
    spec = ArmSpec([], [], 'tool', pad_reach=_pad_reach([[0., .014], [.04, .012], [.08, 0.]]))
    assert spec.reach_at(.06) == pytest.approx(.006)
    assert spec.reach_at(.2) == 0.
    assert ArmSpec([], [], 'tool').reach_at(.04) == 0.
    for bad in ([[0., 1.]], [[.04, 0.], [.02, 0.]], [[0., math.nan], [.1, 0.]]):
        with pytest.raises(ValueError):
            _pad_reach(bad)


def test_home_is_free_of_the_linkages_own_contacts(scene):
    arm, profile = scene
    home = profile['articulation']['home']
    for width in (.085, .04, .012):
        arm.set_joints(dict({n: home[n] for n in arm.spec.arm_joints}, **arm.spec.closing_targets(width, squeeze=0.)))
        assert arm.collisions(allow_fingers=False) == []


def test_pads_close_on_the_cube_at_its_height(scene):
    arm, profile = scene
    home = {n: profile['articulation']['home'][n] for n in arm.spec.arm_joints}
    obj, support = arm_object(), arm.obstacles['place_table']
    plan = plan_pick_place(arm, home, obj, support, seeds=[home])
    grasp = next(s for s in plan['stages'] if s['stage'] == 'down_to_grasp')['waypoints'][-1]
    arm.set_joints(dict(grasp, **arm.spec.closing_targets(.04, squeeze=0.)))
    m, d = arm.model, arm.data
    tips = np.array([d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)] for n in TIPS])
    # The two finger tips straddle the cube symmetrically, level with each other.
    np.testing.assert_allclose(tips.mean(axis=0)[:2], obj.position[:2], atol=.002)
    assert abs(tips[0, 2] - tips[1, 2]) < .002
    assert arm.collisions(allow_fingers=True) == []


def arm_object():
    from robot_lab_utils.sdf_world import extract_dynamic_bodies
    body = extract_dynamic_bodies(str(WORLD))[0]
    return Box(body['name'], body['position'], body['orientation'], body['shape']['size'])
