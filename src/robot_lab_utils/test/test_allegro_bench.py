"""The bench-mounted Allegro (R5.8, 2026-12-10): source hand kept, world anchor, bounded lab contract."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils.allegro_bench import (FINGER_EFFORT, FINGER_JOINTS, GRASP, GRIP, LIFT, articulation,
                                           bench_description)
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world

SOURCE = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/dex_urdf_vendor/'
              'f5e7132f22108164577fea4c25ef99b5cc0e1900/robots/hands/allegro_hand')


def synthetic_hand():
    """Sixteen revolute joints in four chains off base_link, as the source; limits from the source thumb/fingers."""
    robot = ET.Element('robot', name='allegro_right')
    ET.SubElement(robot, 'link', name='base_link')
    for finger in range(4):
        parent = 'base_link'
        for k in range(4):
            index = 4*finger+k
            name = 'link_%d.0' % index
            link = ET.SubElement(robot, 'link', name=name)
            visual = ET.SubElement(link, 'visual')
            ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh', filename='meshes/visual/%s.obj' % name)
            joint = ET.SubElement(robot, 'joint', name='joint_%d.0' % index, type='revolute')
            ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link=name)
            ET.SubElement(joint, 'origin', xyz='0 0 0.02', rpy='0 0 0'); ET.SubElement(joint, 'axis', xyz='0 1 0')
            lower, upper = ('0.263', '1.396') if index == 12 else ('-0.47', '1.7')
            ET.SubElement(joint, 'limit', lower=lower, upper=upper, effort='10', velocity='3.14')
            parent = name
    return ET.tostring(robot, encoding='unicode')


def test_bench_anchors_the_unchanged_hand_and_bounds_the_contract(tmp_path):
    source = synthetic_hand()
    description = bench_description(source, tmp_path)
    assert fixed_to_world(description)
    document = ET.fromstring(description)
    joints = {j.get('name'): j for j in document.findall('joint')}
    # Every source joint is kept with its own limits, under its name made an identifier.
    for joint in ET.fromstring(source).findall('joint'):
        kept = joints[joint.get('name').replace('.', '_')]
        assert ET.tostring(joint.find('limit')) == ET.tostring(kept.find('limit'))
        assert joint.find('parent').get('link').replace('.', '_') == kept.find('parent').get('link')
    assert not any('.' in element.get('name') for element in (*document.findall('link'), *document.findall('joint')))
    assert all(m.get('filename').startswith(str(tmp_path)) for m in document.iter('mesh'))
    assert joints[LIFT].get('type') == 'prismatic' and joints['hand_mount'].find('child').get('link') == 'base_link'
    contract = articulation(description)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    adapter = URDFArticulation(contract, description, model)
    assert set(adapter.masters) == {LIFT, *FINGER_JOINTS} and set(adapter.grip) == set(GRIP)
    for name in FINGER_JOINTS:
        spec = contract['joints'][name]
        assert spec['effort'] == FINGER_EFFORT and spec['kp'] == pytest.approx(40*FINGER_EFFORT)
        assert spec['kd'] == pytest.approx(8*math.sqrt(FINGER_EFFORT), abs=1e-6) and spec['max_velocity'] == .35
    assert contract['home'][LIFT] == contract['joints'][LIFT]['upper']
    assert contract['home']['joint_12_0'] == pytest.approx(.263)   # thumb rotation range excludes zero
    assert all(contract['joints'][n]['lower'] <= v <= contract['joints'][n]['upper'] for n, v in GRASP.items())
    from robot_lab_utils.allegro_bench import GRASP_STAGES, grasp_stages
    pybullet = grasp_stages('pybullet')
    assert [set(stage) for stage in pybullet] == [set(stage) for stage in GRASP_STAGES]
    assert all(contract['joints'][n]['lower'] <= v <= contract['joints'][n]['upper']
               for stage in pybullet for n, v in stage.items())
    assert grasp_stages('isaac') is GRASP_STAGES


def test_bench_refuses_an_unexpected_source(tmp_path):
    source = synthetic_hand().replace('joint_15.0', 'joint_15.1')
    with pytest.raises(ValueError, match='joints missing'):
        bench_description(source, tmp_path)
    with pytest.raises(ValueError, match='mesh path'):
        bench_description(synthetic_hand().replace('meshes/visual/link_0.0.obj', '../link_0.0.obj'), tmp_path)


@pytest.mark.skipif(not (SOURCE/'allegro_hand_right.urdf').is_file(), reason='pinned dex-urdf checkout not provisioned')
def test_pinned_source_builds_a_valid_contract(tmp_path):
    description = bench_description((SOURCE/'allegro_hand_right.urdf').read_text(), SOURCE)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    URDFArticulation(articulation(description), description, model)
    assert all(Path(m.get('filename')).is_file() for m in ET.fromstring(description).iter('mesh'))
