"""The bench-mounted LEAP hand (R5.8, 2026-12-17): numeric joint names made identifiers, source limits kept."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils.leap_bench import FINGER_EFFORT, FINGER_JOINTS, GRIP, HAND, LIFT, articulation, bench_description
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world

SOURCE = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/dex_urdf_vendor/'
              'f5e7132f22108164577fea4c25ef99b5cc0e1900/robots/hands/leap_hand')


def synthetic_hand():
    """A massless root 'base', a fixed palm and sixteen revolute joints named '0'..'15', as the source."""
    robot = ET.Element('robot', name='leap_right')
    ET.SubElement(robot, 'link', name='base')
    ET.SubElement(robot, 'link', name='palm_lower')
    joint = ET.SubElement(robot, 'joint', name='base_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='base'); ET.SubElement(joint, 'child', link='palm_lower')
    for finger in range(4):
        parent = 'palm_lower'
        for k in range(4):
            index = 4*finger+k
            name = 'link_%d' % index
            link = ET.SubElement(robot, 'link', name=name)
            collision = ET.SubElement(link, 'collision')
            ET.SubElement(ET.SubElement(collision, 'geometry'), 'mesh', filename='meshes/collision/white_tip.obj')
            joint = ET.SubElement(robot, 'joint', name=str(index), type='revolute')
            ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link=name)
            ET.SubElement(joint, 'origin', xyz='0 0 0.02', rpy='0 0 0'); ET.SubElement(joint, 'axis', xyz='0 0 -1')
            ET.SubElement(joint, 'limit', lower='-0.314', upper='2.23', effort='0.95', velocity='8.48')
            parent = name
    return ET.tostring(robot, encoding='unicode')


def test_numeric_joints_become_identifiers_and_keep_their_limits(tmp_path):
    source = synthetic_hand()
    description = bench_description(source, tmp_path)
    assert fixed_to_world(description)
    document = ET.fromstring(description)
    joints = {j.get('name'): j for j in document.findall('joint')}
    for joint in ET.fromstring(source).findall('joint'):
        kept = joints[HAND.identifier(joint.get('name'))]
        assert ET.tostring(joint.find('limit') if joint.find('limit') is not None else joint) == \
            ET.tostring(kept.find('limit') if kept.find('limit') is not None else kept)
    assert not any(element.get('name')[0].isdigit() for element in (*document.findall('link'), *document.findall('joint')))
    assert 'palm_lower' in {link.get('name') for link in document.findall('link')}   # link names are kept
    assert joints['hand_mount'].find('child').get('link') == 'base'
    contract = articulation(description)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    adapter = URDFArticulation(contract, description, model)
    assert set(adapter.masters) == {LIFT, *FINGER_JOINTS} and set(adapter.grip) == set(GRIP)
    for name in FINGER_JOINTS:
        spec = contract['joints'][name]
        assert spec['effort'] == FINGER_EFFORT == .95 and spec['kp'] == pytest.approx(40*FINGER_EFFORT)
        assert spec['kd'] == pytest.approx(8*math.sqrt(FINGER_EFFORT), abs=1e-6) and spec['max_velocity'] == .35
    assert contract['home'][LIFT] == contract['joints'][LIFT]['upper']
    assert all(contract['home'][name] == 0. for name in FINGER_JOINTS)


def test_bench_refuses_a_colliding_or_unexpected_source(tmp_path):
    with pytest.raises(ValueError, match='collide'):
        bench_description(synthetic_hand().replace('name="link_3"', 'name="joint_3"'), tmp_path)
    with pytest.raises(ValueError, match='mesh path'):
        bench_description(synthetic_hand().replace('meshes/collision/white_tip.obj', '/tmp/tip.obj', 1), tmp_path)


@pytest.mark.skipif(not (SOURCE/'leap_hand_right.urdf').is_file(), reason='pinned dex-urdf checkout not provisioned')
def test_pinned_source_builds_a_valid_contract(tmp_path):
    from robot_lab_utils.leap_bench import GRASP, GRASP_STAGES
    description = bench_description((SOURCE/'leap_hand_right.urdf').read_text(), SOURCE)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    contract = articulation(description)
    URDFArticulation(contract, description, model)
    assert all(Path(m.get('filename')).is_file() for m in ET.fromstring(description).iter('mesh'))
    assert GRASP == {name: value for stage in GRASP_STAGES for name, value in stage.items()}
    assert all(contract['joints'][n]['lower'] <= v <= contract['joints'][n]['upper'] for n, v in GRASP.items())
    from robot_lab_utils.leap_bench import grasp_stages
    isaac = grasp_stages('isaac')
    # The same joints close in each stage; Isaac also sets the thumb roll, which RELEASE_STAGES opens with the swing.
    assert [set(stage)-{'joint_13'} for stage in isaac] == [set(stage) for stage in GRASP_STAGES]
    assert all(contract['joints'][n]['lower'] <= v <= contract['joints'][n]['upper']
               for stage in isaac for n, v in stage.items())


def test_isaac_declares_its_own_grasp_and_other_backends_keep_the_bench_grasp():
    from robot_lab_utils.leap_bench import GRASP_STAGES, grasp_stages
    assert grasp_stages('pybullet') is GRASP_STAGES and grasp_stages('mujoco') is GRASP_STAGES
    assert grasp_stages('isaac') != GRASP_STAGES
    assert grasp_stages('isaac')[1]['joint_1'] == 1.7 and grasp_stages('isaac')[0]['joint_13'] == .3
