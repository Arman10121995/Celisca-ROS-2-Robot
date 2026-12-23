"""Bench hands carried by a URDF arm (R5.8 arm transport, 2026-12-21): hand_arm and franka_fer."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils import allegro_bench, franka_fer, hand_arm, hand_bench, leap_bench, shadow_bench, ur10e
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world

FRANKA = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/franka_description/'
              '7aeeddc449edf8d62b594f9e36a81da53e7796f9')
DEX = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/dex_urdf_vendor/'
           'f5e7132f22108164577fea4c25ef99b5cc0e1900/robots/hands/allegro_hand')
UR = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/ur_description/'
          'b8de82c3158ee0054d13e33bf4419806996674a1')
ARM = hand_arm.Arm(label='Test arm', joints=('j1', 'j2'), flange_link='link2', home=(('j1', 0.), ('j2', -.5)),
                   dropped_links=('gripper', 'finger'))


def synthetic_arm():
    """world -> link0 (fixed), two revolute joints, a gripper with a finger on the flange."""
    robot = ET.Element('robot', name='arm')
    for name in ('world', 'link0', 'link1', 'link2', 'gripper', 'finger'):
        ET.SubElement(robot, 'link', name=name)
    for name, kind, parent, child in (('weld', 'fixed', 'world', 'link0'), ('j1', 'revolute', 'link0', 'link1'),
                                      ('j2', 'revolute', 'link1', 'link2'), ('grip', 'fixed', 'link2', 'gripper'),
                                      ('finger_joint', 'prismatic', 'gripper', 'finger')):
        joint = ET.SubElement(robot, 'joint', name=name, type=kind)
        ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link=child)
        ET.SubElement(joint, 'origin', xyz='0 0 0.1', rpy='0 0 0')
        if kind != 'fixed':
            ET.SubElement(joint, 'limit', lower='-1', upper='1', effort='12', velocity='2')
    ET.SubElement(robot, 'gazebo', reference='finger')
    return ET.tostring(robot, encoding='unicode')


def synthetic_hand():
    """The Allegro's shape: root base_link, then a serial chain of its sixteen finger joints."""
    robot = ET.Element('robot', name='allegro')
    ET.SubElement(robot, 'link', name='base_link')
    parent = 'base_link'
    for name in allegro_bench.FINGER_JOINTS:
        link = ET.SubElement(robot, 'link', name='link_'+name)
        ET.SubElement(ET.SubElement(ET.SubElement(link, 'collision'), 'geometry'), 'box', size='0.01 0.01 0.01')
        joint = ET.SubElement(robot, 'joint', name=name.replace('_0', '.0'), type='revolute')
        ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link='link_'+name)
        ET.SubElement(joint, 'origin', xyz='0 0 0.01', rpy='0 0 0'); ET.SubElement(joint, 'axis', xyz='1 0 0')
        ET.SubElement(joint, 'limit', lower='-0.2', upper='1.6', effort='10', velocity='3.14')
        parent = 'link_'+name
    return ET.tostring(robot, encoding='unicode')


def test_the_hand_replaces_the_gripper_on_a_level_adapter(tmp_path):
    description = hand_arm.arm_description(ARM, synthetic_arm(), allegro_bench.HAND, synthetic_hand(), tmp_path,
                                           allegro_bench.ARM_MOUNT_XYZ, 'arm_hand')
    assert fixed_to_world(description)
    document = ET.fromstring(description)
    links = {link.get('name') for link in document.findall('link')}
    joints = {j.get('name'): j for j in document.findall('joint')}
    assert not {'gripper', 'finger'} & links and not {'grip', 'finger_joint'} & set(joints)
    assert not [g for g in document.findall('gazebo') if g.get('reference') == 'finger']
    adapter = joints[hand_arm.ADAPTER+'_mount']
    assert adapter.find('parent').get('link') == 'link2'
    assert [float(v) for v in adapter.find('origin').get('rpy').split()] == pytest.approx([math.pi, 0., 0.])
    mount = joints['hand_mount']
    assert mount.find('parent').get('link') == hand_arm.ADAPTER and mount.find('child').get('link') == 'base_link'
    assert [float(v) for v in mount.find('origin').get('xyz').split()] == pytest.approx(allegro_bench.ARM_MOUNT_XYZ)
    # The hand keeps its bench names and declared friction.
    assert set(allegro_bench.FINGER_JOINTS) <= set(joints)
    assert {g.get('reference') for g in document.findall('gazebo')} == {'link_'+n for n in allegro_bench.FINGER_JOINTS}


def test_the_arm_refuses_a_link_left_on_the_removed_gripper(tmp_path):
    with pytest.raises(ValueError, match='hangs from the removed gripper'):
        hand_arm.arm_description(hand_arm.Arm('Test arm', ('j1', 'j2'), 'link2', (), ('gripper',)), synthetic_arm(),
                                 allegro_bench.HAND, synthetic_hand(), tmp_path, allegro_bench.ARM_MOUNT_XYZ, 'x')
    with pytest.raises(ValueError, match='names collide'):
        hand_arm.arm_description(ARM, synthetic_arm().replace('link1', 'base_link'), allegro_bench.HAND,
                                 synthetic_hand(), tmp_path, allegro_bench.ARM_MOUNT_XYZ, 'x')


def test_the_contract_declares_lab_servos_from_the_source_limits(tmp_path):
    description = hand_arm.arm_description(ARM, synthetic_arm(), allegro_bench.HAND, synthetic_hand(), tmp_path,
                                           allegro_bench.ARM_MOUNT_XYZ, 'arm_hand')
    contract = hand_arm.articulation(ARM, allegro_bench.HAND, description)
    assert contract['joints']['j1'] == dict(hand_bench.servo(12., '2'), lower=-1., upper=1.)
    assert contract['home'] == dict(j1=0., j2=-.5, **{n: 0. for n in allegro_bench.FINGER_JOINTS})
    assert {n: contract['joints'][n] for n in allegro_bench.FINGER_JOINTS} == \
        hand_bench.hand_servos(allegro_bench.HAND, description)
    assert contract['grip_joints'] == list(allegro_bench.GRIP) and 'isaac_joint_armature' not in contract
    model = tmp_path/'robot.urdf'; model.write_text(description)
    URDFArticulation(contract, description, model)
    with pytest.raises(ValueError, match='outside its source range'):
        hand_arm.articulation(hand_arm.Arm('Test arm', ('j1', 'j2'), 'link2', (('j1', 2.), ('j2', 0.))),
                              allegro_bench.HAND, description)


def test_the_arm_contract_keeps_a_grippers_own_couplings():
    coupled = hand_bench.Hand(label='Test gripper', finger_joints=('master',), root_link='palm', grip=('master',),
                              mount_xyz=(0., 0., 0.), mount_rpy=(0., 0., 0.), effort=1., friction=1.,
                              couplings=(('follower', 'master'),), gear_erp=.9)
    assert hand_bench.hand_couplings(coupled) == dict(
        couplings=dict(follower=dict(joint='master', multiplier=1., mechanical=True)),
        isaac_mechanical_mimic=True, pybullet_gear_erp=.9)
    assert hand_bench.hand_couplings(allegro_bench.HAND) == dict(couplings={})


def test_the_adapter_takes_the_bench_hand_pose_over_the_block():
    root = [0., 0., hand_bench.MOUNT_HEIGHT+allegro_bench.GRASP_LIFT]
    root = [r+m for r, m in zip(root, allegro_bench.HAND.mount_xyz)]
    offset = hand_arm.adapter_offset(root, allegro_bench.BENCH_BLOCK, allegro_bench.ARM_MOUNT_XYZ)
    assert offset == pytest.approx((-.028, 0., .0694))


@pytest.mark.parametrize('bench', [allegro_bench, leap_bench, shadow_bench])
def test_the_bench_block_is_the_bench_world_block(bench):
    name = bench.__name__.rsplit('.', 1)[-1]
    world = Path(__file__).resolve().parents[2]/'robot_lab_maps/maps'/name/'worlds'/(name+'.world')
    model = next(m for m in ET.parse(world).getroot().iter('model') if m.get('name') == 'grasp_block')
    assert [float(v) for v in model.findtext('pose').split()[:3]] == pytest.approx(bench.BENCH_BLOCK)


def test_pybullet_keeps_the_mass_the_description_declares():
    robot = ET.fromstring('<robot name="r"><link name="frame"/><link name="a"><inertial><mass value="1.5"/></inertial></link>'
                          '<link name="b"><inertial><mass value="0.25"/></inertial></link></robot>')
    # Bullet would give the frame 1 kg; the spawner refuses an import that differs from the expected mass.
    assert hand_bench.pybullet_masses(ET.tostring(robot, encoding='unicode')) == dict(
        pybullet_explicit_massless_frames=True, pybullet_expected_mass_kg=1.75)


@pytest.mark.skipif(not (FRANKA/'robots/fer/kinematics.yaml').is_file(), reason='pinned franka_description not provisioned')
def test_fer_is_built_from_the_franka_data():
    description = franka_fer.fer_description(FRANKA)
    document = ET.fromstring(description)
    joints = {j.get('name'): j for j in document.findall('joint')}
    assert [n for n, j in joints.items() if j.get('type') == 'revolute'] == list(franka_fer.JOINTS)
    assert fixed_to_world(description)
    assert joints['fer_joint4'].find('limit').get('upper') == '-0.0698'
    assert joints['fer_joint8'].find('origin').get('xyz') == '0 0 0.107'
    assert all(Path(m.get('filename')).is_file() for m in document.iter('mesh'))
    assert all(joints[n].find('limit') is not None and float(joints[n].find('limit').get('lower')) <= v
               <= float(joints[n].find('limit').get('upper')) for n, v in franka_fer.READY.items())


@pytest.mark.skipif(not (FRANKA/'robots/fer/kinematics.yaml').is_file() or not DEX.is_dir(),
                    reason='pinned franka_description and dex-urdf not provisioned')
def test_the_pinned_allegro_on_the_fer_builds_a_valid_contract(tmp_path):
    source = (DEX/'allegro_hand_right.urdf').read_text()
    description = hand_arm.arm_description(hand_arm.FER, franka_fer.fer_description(FRANKA), allegro_bench.HAND,
                                           source, DEX, allegro_bench.ARM_MOUNT_XYZ, 'asset_allegro_fer')
    contract = hand_arm.articulation(hand_arm.FER, allegro_bench.HAND, description)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    URDFArticulation(contract, description, model)
    assert contract['joints']['fer_joint1']['kp'] == pytest.approx(40*87.)
    # The arm at the Franka ready pose; the hand at its bench home (the thumb rotation's range excludes zero).
    assert contract['home'] == dict(franka_fer.READY, **hand_bench.hand_home(hand_bench.hand_servos(allegro_bench.HAND, description)))
    assert contract['home']['joint_12_0'] == pytest.approx(.263)


@pytest.mark.skipif(not (UR/'config/ur10e').is_dir(), reason='pinned ur_description not provisioned')
def test_ur10e_is_built_from_the_universal_robots_data():
    description = ur10e.ur10e_description(UR)
    document = ET.fromstring(description)
    joints = {j.get('name'): j for j in document.findall('joint')}
    assert [n for n, j in joints.items() if j.get('type') == 'revolute'] == list(ur10e.JOINTS)
    assert fixed_to_world(description)
    # The elbow turns half a turn each way (the source's planning limit), the !degrees scalars read as radians.
    assert float(joints['elbow_joint'].find('limit').get('upper')) == pytest.approx(math.pi)
    assert float(joints['shoulder_pan_joint'].find('limit').get('effort')) == 330.
    assert sum(float(m.get('value')) for m in document.iterfind('link/inertial/mass')) == pytest.approx(33.1, abs=.1)
    assert all(Path(m.get('filename')).is_file() for m in document.iter('mesh'))


@pytest.mark.skipif(not (FRANKA/'robots/fer/kinematics.yaml').is_file() or not (UR/'config/ur10e').is_dir() or not DEX.is_dir(),
                    reason='pinned arm and hand sources not provisioned')
@pytest.mark.parametrize('bench, arm, build, entry', [
    (leap_bench, 'fer', lambda: franka_fer.fer_description(FRANKA), 'leap_hand/leap_hand_right.urdf'),
    (shadow_bench, 'ur10e', lambda: ur10e.ur10e_description(UR), 'shadow_hand/shadow_hand_right.urdf')])
def test_the_pinned_hands_on_their_arms_build_valid_contracts(tmp_path, bench, arm, build, entry):
    assert hand_arm.arm_name(bench) == arm
    source = DEX.parent/entry
    description = hand_arm.arm_description(hand_arm.ARMS[arm], build(), bench.HAND, source.read_text(), source.parent,
                                           bench.ARM_MOUNT_XYZ, 'arm_hand')
    contract = hand_arm.articulation(hand_arm.ARMS[arm], bench.HAND, description)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    URDFArticulation(contract, description, model)
    assert set(contract['joints']) == {*hand_arm.ARMS[arm].joints, *bench.FINGER_JOINTS}
    assert contract['grip_joints'] == list(bench.GRIP)
    # The FER's zero pose stands up; the UR10e's would put the hand in the posts, so every joint starts at home.
    spawn = URDFArticulation(contract, description, model).spawn_positions
    assert ({n: spawn[n] for n in ur10e.JOINTS} == ur10e.HOME) if arm == 'ur10e' else 'spawn_at_home' not in contract
