"""Pick-and-place planning for the wide linkage gripper: the Robotiq 2F-140 on the Franka FER (R5.7)."""
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robot_lab_mujoco.arm_pick_place import ArmScene, ArmSpec, Box, plan_pick_place  # noqa: E402

MAPS = Path(__file__).resolve().parents[2] / 'robot_lab_maps/maps'
KNUCKLE = 'robotiq_140_finger_joint'
PADS = ('robotiq_140_left_inner_finger', 'robotiq_140_right_inner_finger')
# The object's width between the pads, by world.
WORLDS = {'arm_pick_place_lab': .04, 'arm_pick_place_wide': .10}


@pytest.fixture(scope='module')
def robot():
    try:
        from robot_lab_utils.installed_assets import installed_profiles
        from robot_lab_utils.urdf_articulation import grip_aperture_samples
        profile = installed_profiles('robots')['asset_robotiq140_fer']
        from robot_lab_adapter.legged_training import _package_map
        from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
        urdf = Path(profile['xacro']).read_text()
        spec = ArmSpec.from_config(profile['pick_place'])
        spec.aperture = grip_aperture_samples(profile['articulation'], KNUCKLE)
        mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='rq')
    except Exception:  # noqa: BLE001
        pytest.skip('the provisioned Robotiq 2F-140 FER and installed packages are needed')
    return mjcf, spec, profile


@pytest.fixture(params=sorted(WORLDS))
def scene(request, robot):
    from robot_lab_utils.sdf_world import extract_dynamic_bodies, extract_static_shapes
    mjcf, spec, profile = robot
    world = str(MAPS / request.param / 'worlds' / f'{request.param}.world')
    shapes, _ = extract_static_shapes(world, lambda uri, base: '', exclude_dynamic=True)
    obstacles = [Box(s['model'], s['position'], s['orientation'], s['size']) for s in shapes if s['type'] == 'box']
    body = extract_dynamic_bodies(world)[0]
    obj = Box(body['name'], body['position'], body['orientation'], body['shape']['size'])
    home = {n: profile['articulation']['home'][n] for n in spec.arm_joints}
    return ArmScene(mjcf, spec, obstacles, obj), obj, home, WORLDS[request.param]


def test_home_is_free_of_the_linkages_own_contacts(scene):
    arm, _, home, _ = scene
    for width in (.115, .06, .012):
        arm.set_joints(dict(home, **arm.spec.closing_targets(width, squeeze=0.)))
        assert arm.collisions(allow_fingers=False) == []


def test_pads_close_on_the_object(scene):
    arm, obj, home, width = scene
    plan = plan_pick_place(arm, home, obj, arm.obstacles['place_table'], seeds=[home])
    grasp = next(s for s in plan['stages'] if s['stage'] == 'down_to_grasp')['waypoints'][-1]
    arm.set_joints(dict(grasp, **arm.spec.closing_targets(width, squeeze=0.)))
    m, d = arm.model, arm.data
    pads = np.array([d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)] for n in PADS])
    np.testing.assert_allclose(pads.mean(axis=0)[:2], obj.position[:2], atol=.002)
    assert abs(pads[0, 2] - pads[1, 2]) < .002
    assert arm.collisions(allow_fingers=True) == []
