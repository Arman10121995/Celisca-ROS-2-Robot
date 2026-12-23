"""Arm transport planning for a bench hand on a URDF arm (R5.8, hand_transport.py, 2026-12-21)."""
import glob
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robot_lab_mujoco import hand_transport  # noqa: E402
from robot_lab_mujoco.arm_pick_place import ArmScene, Box, PlanningError  # noqa: E402

WORLD = Path(__file__).resolve().parents[2]/'robot_lab_maps/maps/allegro_fer_transport/worlds/allegro_fer_transport.world'
MODELS = '/workspace/molar/robot_lab_runtime/external_assets/models/asset_%s_%s/*/robot.urdf'
# Measured closed Allegro angles from the PyBullet round (results/pybullet-*.json): the middle finger's middle joint
# stopped by the post at -0.014 against its 0.4 target.
CLOSED = dict(joint_1_0=1.569, joint_2_0=.4, joint_3_0=.398, joint_5_0=1.566, joint_6_0=-.014, joint_7_0=.395,
              joint_9_0=1.567, joint_10_0=.4, joint_11_0=.396, joint_12_0=.8, joint_13_0=.405, joint_14_0=1.184,
              joint_15_0=1.15)


def test_tool_frame_follows_fixed_joints_into_the_merged_body():
    robot = ET.Element('robot', name='r')
    for name in ('base', 'flange', 'plate'):
        ET.SubElement(robot, 'link', name=name)
    for name, parent, child, xyz, rpy in (('f', 'base', 'flange', '0 0 0.107', '0 0 0'),
                                          ('p', 'flange', 'plate', '0 0 0.01', '%r 0 0' % math.pi)):
        joint = ET.SubElement(robot, 'joint', name=name, type='fixed')
        ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link=child)
        ET.SubElement(joint, 'origin', xyz=xyz, rpy=rpy)
    body, offset, quat = hand_transport.tool_frame(ET.tostring(robot, encoding='unicode'), {'base'}, 'plate')
    assert body == 'base' and offset == pytest.approx((0., 0., .117))
    assert np.abs(quat) == pytest.approx((0., 1., 0., 0.), abs=1e-9)
    with pytest.raises(ValueError, match='not fixed'):
        hand_transport.tool_frame(ET.tostring(robot, encoding='unicode').replace('type="fixed"', 'type="revolute"', 1),
                                  {'nothing'}, 'plate')


def robot_parts(bench):
    """(MJCF, planning spec, contract) of the newest provisioned robot that carries a bench module's hand."""
    try:
        from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
        from robot_lab_utils import hand_arm
    except Exception:  # noqa: BLE001
        pytest.skip('the installed packages are needed')
    hand = bench.__name__.rsplit('.', 1)[-1].replace('_bench', '').replace('_transport', '')
    found = sorted(glob.glob(MODELS % (hand, hand_arm.arm_name(bench))), key=os.path.getmtime)
    if not found:
        pytest.skip('the provisioned robot is needed (scripts/provision_hand_arm.py %s)' % hand)
    description = Path(found[-1]).read_text()
    contract = json.loads((Path(found[-1]).parent/'integration.json').read_text())['articulation']
    mjcf = _build_mjcf_from_urdf(description, {}, robot_name='hand_transport_robot')
    model = mujoco.MjModel.from_xml_string(mjcf)
    tool, offset, quat = hand_transport.tool_frame(description, {model.body(i).name for i in range(model.nbody)},
                                                   hand_arm.ADAPTER)
    spec = hand_transport.arm_spec(contract, hand_arm.ARMS[hand_arm.arm_name(bench)].joints, bench.FINGER_JOINTS, tool,
                                   offset, quat)
    return mjcf, spec, contract


@pytest.fixture(scope='module')
def scene_parts():
    from robot_lab_utils import allegro_bench
    return robot_parts(allegro_bench)


def scene_for(scene_parts, world=WORLD):
    mjcf, spec, _contract = scene_parts
    boxes = {}
    for model in ET.parse(world).getroot().iter('model'):
        size = model.find('.//collision/geometry/box/size')
        if size is not None:
            boxes[model.get('name')] = ([float(v) for v in model.findtext('pose').split()[:3]], [float(v) for v in size.text.split()])
    obstacles = [hand_transport.support_box(n, *boxes[n]) for n in boxes if n.startswith(('pick_', 'place_'))]
    obstacles.append(Box('ground_plane', *boxes['ground_plane'][:1], [1., 0., 0., 0.], boxes['ground_plane'][1], floor=True))
    return ArmScene(mjcf, spec, obstacles, Box('grasp_block', boxes['grasp_block'][0], [1., 0., 0., 0.], boxes['grasp_block'][1]))


def test_the_transport_plans_from_the_measured_grasp(scene_parts):
    _mjcf, spec, contract = scene_parts
    scene = scene_for(scene_parts)
    home = {n: contract['home'][n] for n in spec.arm_joints}
    opened = {n: contract['home'][n] for n in spec.finger_joints}
    block = np.array([.45, -.15, .225])
    offset = np.array((-.028, 0., .0694))
    plan = hand_transport.plan_approach(scene, home, home, opened, block+offset)
    grasp = plan['down_to_grasp'][-1]
    scene.set_joints(dict(grasp, **opened))
    assert scene.tcp()[0] == pytest.approx(block+offset, abs=.003)
    fingers = dict(opened, **CLOSED)
    assert hand_transport.support_fingers(scene, grasp, fingers, 'pick_post') >= {'joint_6_0'}
    lift = hand_transport.plan_lift(scene, grasp, fingers, 'pick_post')['lift']
    scene.set_joints(dict(lift[-1], **fingers))
    assert scene.tcp()[0][2] == pytest.approx(block[2]+offset[2]+.05, abs=.003)
    # Planned at the closing target, the middle finger's tip would come down on the place post's edge; the set-down
    # moves until the hand keeps PLACE_CLEARANCE_M from it and the block's centre stays over the post.
    grip = dict(fingers, joint_6_0=CLOSED['joint_6_0']+.05)
    transfer = hand_transport.plan_transfer(scene, lift[-1], grip, np.array([.45, .15, .225])+offset, 'pick_post', 'place_post')
    dx, dy = transfer['place_offset']
    assert math.hypot(dx, dy) <= hand_transport.PLACE_SEARCH_M + 1e-9 and abs(dx) <= .015-hand_transport.SUPPORT_INSET_M
    assert hand_transport._support_gap(scene, transfer['lower'], grip, 'place_post') >= hand_transport.PLACE_CLEARANCE_M
    departure = hand_transport.plan_departure(scene, transfer['lower'][-1], home, opened, 'place_post')
    assert departure['return_home'][-1] == home


def test_an_open_hand_may_not_sweep_through_the_released_block(scene_parts):
    _mjcf, spec, contract = scene_parts
    scene = scene_for(scene_parts)
    home = {n: contract['home'][n] for n in spec.arm_joints}
    opened = {n: contract['home'][n] for n in spec.finger_joints}
    plan = hand_transport.plan_approach(scene, home, home, opened, np.array([.45, -.15, .225])+(-.028, 0., .0694))
    grasp = plan['down_to_grasp'][-1]
    # The released block where the open middle finger is: a collision unless the hand holds it (the December 21 home
    # move tilted the open hand through the block it had just set down).
    scene.set_joints(dict(grasp, **opened))
    m = scene.model
    body = int(m.jnt_bodyid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'joint_6_0')])
    finger = next(g for g in scene.finger_geoms if int(m.geom_bodyid[g]) == body)
    scene.move_object(scene.data.geom_xpos[finger].copy(), [1., 0., 0., 0.])
    assert hand_transport._hits(scene, object_clearance=False)
    assert not hand_transport._hits(scene, object_clearance=False, holding=True)
    with pytest.raises(PlanningError):
        hand_transport._segment(scene, grasp, home, opened)


def test_a_hand_closed_under_the_block_leaves_and_enters_its_pedestals_sideways():
    from robot_lab_utils import hand_arm, hand_bench, leap_bench
    parts = robot_parts(leap_bench)
    _mjcf, spec, contract = parts
    scene = scene_for(parts, WORLD.parents[2]/'leap_fer_transport/worlds/leap_fer_transport.world')
    home = {n: contract['home'][n] for n in spec.arm_joints}
    opened = {n: contract['home'][n] for n in spec.finger_joints}
    # Measured closed LEAP angles (Isaac, 2026-12-23, results/try-isaac-1.json); the other joints stayed at zero.
    fingers = dict(opened, joint_1=1.694, joint_5=1.692, joint_9=1.695, joint_12=1.561, joint_13=.241, joint_14=.248)
    root = np.add((0., 0., hand_bench.MOUNT_HEIGHT+leap_bench.GRASP_LIFT), leap_bench.HAND.mount_xyz)
    offset = np.array(hand_arm.adapter_offset(root, leap_bench.BENCH_BLOCK, leap_bench.ARM_MOUNT_XYZ))
    block, pick, place = np.array([.45, -.15, .22]), ('pick_plate', 'pick_stem'), ('place_plate', 'place_stem')
    grasp = hand_transport.plan_approach(scene, home, home, opened, block+offset)['down_to_grasp'][-1]
    exit_ = leap_bench.SIDE_EXIT
    lift = hand_transport.plan_lift(scene, grasp, fingers, pick, side_exit=exit_)['lift']
    scene.set_joints(dict(lift[-1], **fingers))
    assert scene.tcp()[0] == pytest.approx(block+offset+[*exit_, .05], abs=.003)
    transfer = hand_transport.plan_transfer(scene, lift[-1], fingers, block+offset+[0., .3, 0.], pick, place, side_exit=exit_)
    assert hand_transport._support_gap(scene, transfer['lower'], fingers, place) >= hand_transport.PLACE_CLEARANCE_M
    # Straight down, the fingertips under the block would meet the plate.
    with pytest.raises(PlanningError):
        hand_transport.plan_transfer(scene, lift[-1], fingers, block+offset+[0., .3, 0.], pick, place)


def test_the_allegro_transport_grasp_lifts_straight_off_its_post():
    from robot_lab_utils import allegro_transport, hand_arm, hand_bench
    parts = robot_parts(allegro_transport)
    _mjcf, spec, contract = parts
    scene = scene_for(parts)
    home = {n: contract['home'][n] for n in spec.arm_joints}
    opened = {n: contract['home'][n] for n in spec.finger_joints}
    fingers = dict(opened, **allegro_transport.GRASP)
    root = np.add((0., 0., hand_bench.MOUNT_HEIGHT+allegro_transport.GRASP_LIFT), allegro_transport.HAND.mount_xyz)
    offset = np.array(hand_arm.adapter_offset(root, allegro_transport.BENCH_BLOCK, allegro_transport.ARM_MOUNT_XYZ))
    block = np.array([.45, -.15, .225])
    grasp = hand_transport.plan_approach(scene, home, home, opened, block+offset)['down_to_grasp'][-1]
    # The bench grasp rests its middle finger on the post; this one may touch it with the thumb tip only.
    assert hand_transport.support_fingers(scene, grasp, fingers, 'pick_post') <= {
        'joint_12_0', 'joint_13_0', 'joint_14_0', 'joint_15_0'}
    lift = hand_transport.plan_lift(scene, grasp, fingers, 'pick_post')['lift']
    transfer = hand_transport.plan_transfer(scene, lift[-1], fingers, block+offset+[0., .3, 0.], 'pick_post', 'place_post')
    assert hand_transport._support_gap(scene, transfer['lower'], fingers, 'place_post') >= hand_transport.PLACE_CLEARANCE_M


def test_a_coupled_gripper_plans_with_its_followers_closed():
    from robot_lab_utils import hand_arm, hand_bench, robotiq_bench
    parts = robot_parts(robotiq_bench)
    _mjcf, spec, contract = parts
    assert spec.couplings == {name: (robotiq_bench.KNUCKLE, 1.) for name in robotiq_bench.FOLLOWERS}
    scene = scene_for(parts, WORLD.parents[2]/'robotiq_fer_transport/worlds/robotiq_fer_transport.world')
    home = {n: contract['home'][n] for n in spec.arm_joints}
    opened = {n: contract['home'][n] for n in spec.finger_joints}
    root = np.add((0., 0., hand_bench.MOUNT_HEIGHT+robotiq_bench.GRASP_LIFT), robotiq_bench.HAND.mount_xyz)
    offset = np.array(hand_arm.adapter_offset(root, robotiq_bench.BENCH_BLOCK, robotiq_bench.ARM_MOUNT_XYZ))
    block = np.array([.45, -.15, .22])
    grasp = hand_transport.plan_approach(scene, home, home, opened, block+offset)['down_to_grasp'][-1]
    # Pads on the block's faces: the measured knuckle angle of the bench rounds.
    closed = {robotiq_bench.KNUCKLE: .45}
    scene.set_joints(dict(grasp, **closed))
    m = scene.model
    for name in robotiq_bench.FOLLOWERS:
        assert scene.data.qpos[m.jnt_qposadr[m.joint(name).id]] == pytest.approx(.45)
    lift = hand_transport.plan_lift(scene, grasp, closed, 'pick_post')['lift']
    transfer = hand_transport.plan_transfer(scene, lift[-1], closed, block+offset+[0., .3, 0.], 'pick_post', 'place_post')
    assert hand_transport._support_gap(scene, transfer['lower'], closed, 'place_post') >= hand_transport.PLACE_CLEARANCE_M
