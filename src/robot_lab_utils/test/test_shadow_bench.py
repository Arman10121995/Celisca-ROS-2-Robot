"""The bench-mounted Shadow Hand (R5.8, 2026-12-21): its own world link dropped, wrist servos declared, limits kept."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils.shadow_bench import (FINGER_EFFORT, FINGER_JOINTS, GRIP, HAND, LIFT, WRIST_EFFORT, WRIST_JOINTS,
                                          articulation, bench_description)
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world

SOURCE = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/dex_urdf_vendor/'
              'f5e7132f22108164577fea4c25ef99b5cc0e1900/robots/hands/shadow_hand')


def synthetic_hand():
    """The source's shape: world -> forearm (fixed, a quarter turn), then a serial chain of every bench joint."""
    robot = ET.Element('robot', name='shadow_right')
    ET.SubElement(robot, 'link', name='world')
    ET.SubElement(robot, 'link', name='forearm')
    joint = ET.SubElement(robot, 'joint', name='world_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='world'); ET.SubElement(joint, 'child', link='forearm')
    ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 1.57079')
    parent = 'forearm'
    for name in FINGER_JOINTS:
        link = ET.SubElement(robot, 'link', name=name.lower()+'_link')
        collision = ET.SubElement(link, 'collision')
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'mesh', filename='meshes/collision/f_knuckle_E3M5.obj')
        joint = ET.SubElement(robot, 'joint', name=name, type='revolute')
        ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link=link.get('name'))
        ET.SubElement(joint, 'origin', xyz='0 0 0.01', rpy='0 0 0'); ET.SubElement(joint, 'axis', xyz='1 0 0')
        upper, effort = dict(WRJ1=('0.49', '30'), WRJ2=('0.17', '10'), THJ1=('1.57', '1.0')).get(name, ('1.57', '2'))
        ET.SubElement(joint, 'limit', lower='-0.26', upper=upper, effort=effort, velocity='2.0')
        parent = link.get('name')
    return ET.tostring(robot, encoding='unicode')


def test_the_bench_replaces_the_source_world_link_and_declares_wrist_servos(tmp_path):
    source = synthetic_hand()
    description = bench_description(source, tmp_path)
    assert fixed_to_world(description)
    document = ET.fromstring(description)
    joints = {j.get('name'): j for j in document.findall('joint')}
    assert [link.get('name') for link in document.findall('link')].count('world') == 1
    assert 'world_joint' not in joints and joints['hand_mount'].find('child').get('link') == 'forearm'
    for joint in ET.fromstring(source).findall('joint'):
        if joint.get('name') != 'world_joint':
            assert ET.tostring(joint.find('limit')) == ET.tostring(joints[joint.get('name')].find('limit'))
    contract = articulation(description)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    adapter = URDFArticulation(contract, description, model)
    assert set(adapter.masters) == {LIFT, *FINGER_JOINTS} and set(adapter.grip) == set(GRIP)
    assert not set(GRIP) & {*WRIST_JOINTS, 'THJ5', 'FFJ4', 'MFJ4', 'RFJ4', 'LFJ4', 'LFJ5'}
    for name in FINGER_JOINTS:
        spec = contract['joints'][name]
        effort = WRIST_EFFORT if name in WRIST_JOINTS else 1. if name == 'THJ1' else FINGER_EFFORT
        assert spec['effort'] == effort and spec['kp'] == pytest.approx(40*effort)
        assert spec['kd'] == pytest.approx(8*math.sqrt(effort), abs=1e-6) and spec['max_velocity'] == .35
    assert contract['home'][LIFT] == contract['joints'][LIFT]['upper']
    assert all(contract['home'][name] == 0. for name in FINGER_JOINTS)
    # Isaac only: the Menagerie Shadow joint armature on every hand joint, never on the bench lift.
    assert contract['isaac_joint_armature'] == {name: 2e-4 for name in FINGER_JOINTS}


def test_bench_refuses_a_source_world_link_it_cannot_drop(tmp_path):
    with pytest.raises(ValueError, match='not a fixed joint from world'):
        bench_description(synthetic_hand().replace('name="world_joint" type="fixed"', 'name="world_joint" type="revolute"'), tmp_path)
    with pytest.raises(ValueError, match='not a fixed joint from world'):
        bench_description(synthetic_hand().replace('name="world_joint"', 'name="base_joint"'), tmp_path)
    with pytest.raises(ValueError, match='carries geometry'):
        bench_description(synthetic_hand().replace('<link name="world" />', '<link name="world"><inertial /></link>'), tmp_path)


@pytest.mark.skipif(not (SOURCE/'shadow_hand_right.urdf').is_file(), reason='pinned dex-urdf checkout not provisioned')
def test_pinned_source_builds_a_valid_contract(tmp_path):
    description = bench_description((SOURCE/'shadow_hand_right.urdf').read_text(), SOURCE)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    contract = articulation(description)
    URDFArticulation(contract, description, model)
    assert all(Path(m.get('filename')).is_file() for m in ET.fromstring(description).iter('mesh'))
    revolute = {j.get('name') for j in ET.fromstring(description).findall('joint') if j.get('type') == 'revolute'}
    assert revolute == set(FINGER_JOINTS) and len(revolute) == 24
    assert HAND.root_link == 'forearm'
    from robot_lab_utils.shadow_bench import GRASP, GRASP_STAGES
    assert GRASP == {name: value for stage in GRASP_STAGES for name, value in stage.items()}
    # Each grasp target keeps 0.1 rad inside the source limits: a pad loaded at a stop pushes past the bound.
    from robot_lab_utils.shadow_bench import grasp_stages
    assert all(contract['joints'][n]['lower']+.099 <= v <= contract['joints'][n]['upper']-.099
               for simulator in ('pybullet', 'isaac') for stage in grasp_stages(simulator) for n, v in stage.items())
    assert not set(GRASP) & {*WRIST_JOINTS, *(n for n in FINGER_JOINTS if n[:2] in ('RF', 'LF'))}


def test_isaac_declares_its_own_thumb_tip_flexion():
    from robot_lab_utils.shadow_bench import GRASP_STAGES, grasp_stages
    assert grasp_stages('pybullet') is GRASP_STAGES and grasp_stages('mujoco') is GRASP_STAGES
    isaac = grasp_stages('isaac')
    assert isaac[0] == GRASP_STAGES[0] and isaac[1]['THJ1'] == .05
    assert {k: v for k, v in isaac[1].items() if k != 'THJ1'} == {k: v for k, v in GRASP_STAGES[1].items() if k != 'THJ1'}
