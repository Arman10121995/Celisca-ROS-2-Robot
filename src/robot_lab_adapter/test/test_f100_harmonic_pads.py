from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest

from robot_lab_adapter.gz_f100_contacts import PadNormalForces
from robot_lab_adapter.prepare_f100_harmonic import add_finger_contact_sensors


@pytest.mark.parametrize('split', [False, True])
def test_pad_feedback_preserves_cad_collision_and_rigid_inertia(split):
    model = ET.Element('model', name='f100')
    for side in ('left', 'right'):
        finger = ET.SubElement(model, 'link', name=f'pro630_gripper_{side}1')
        finger.append(ET.fromstring('''
            <inertial><pose>0.01 0.02 0.03 0 0 0</pose><mass>0.1</mass>
            <inertia><ixx>0.002</ixx><iyy>0.003</iyy><izz>0.004</izz>
            <ixy>0.0001</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        '''))
        for name in ('mount', 'jaw', 'cad_pad_contact_collision'):
            collision = ET.SubElement(finger, 'collision', name=name)
            ET.SubElement(collision, 'pose').text = '0.002 0 0 0 0 0'

    topics, bindings = add_finger_contact_sensors(model, split_pads=split)

    for side, sensors in topics.items():
        assert len(sensors) == 3
        name = f'pro630_gripper_{side}1'
        finger = model.find(f"link[@name='{name}']")
        if not split:
            assert bindings == {}
            assert len(finger.findall('collision')) == 3
            continue
        pad = model.find(f"link[@name='{name}_pad']")
        assert len(pad.findall('collision')) == 1
        assert len(finger.findall('collision')) == 2
        assert pad.find('pose').get('relative_to') == name
        assert pad.findtext('collision/pose') == '0.002 0 0 0 0 0'
        joint = model.find(f"joint[@name='{name}_pad_fixed']")
        assert (joint.get('type'), joint.findtext('parent'), joint.findtext('child')) == ('fixed', name, name + '_pad')
        assert pad.findtext('inertial/pose') == finger.findtext('inertial/pose')
        for path, original in [('mass', .1), ('inertia/ixx', .002), ('inertia/iyy', .003),
                               ('inertia/izz', .004), ('inertia/ixy', .0001), ('inertia/ixz', 0), ('inertia/iyz', 0)]:
            assert sum(float(link.findtext('inertial/' + path)) for link in (finger, pad)) == pytest.approx(original)
        assert pad.findtext('sensor/contact/collision') == 'cad_pad_contact_collision'
        assert bindings[side]['collision'] == f'f100::{name}_pad::cad_pad_contact_collision'
        assert bindings[side]['topic_suffix'] in sensors


def test_pad_feedback_requires_exact_live_pad_payload_pairs():
    reader = PadNormalForces.__new__(PadNormalForces)
    reader.payloads = {'block::link::shape': 'block'}
    reader.samples = {}
    header = SimpleNamespace(stamp=SimpleNamespace(sec=10, nsec=0))

    def contact(first, second, load):
        force = SimpleNamespace(x=0., y=load, z=0.)
        return SimpleNamespace(collision1=SimpleNamespace(name=first), collision2=SimpleNamespace(name=second),
                               wrench=[SimpleNamespace(body_1_wrench=SimpleNamespace(force=force))])

    reader.reader('left', 'robot::left_pad::shape')(SimpleNamespace(header=header, contact=[
        contact('block::link::shape', 'robot::left_pad::shape', 2.),
        contact('robot::left_finger::shape', 'block::link::shape', 8.),
        contact('robot::left_pad::shape', 'unrelated::link::shape', 6.),
        contact('robot::left_pad::shape', 'block::link::shape', float('nan')),
    ]))
    reader.reader('right', 'robot::right_pad::shape')(SimpleNamespace(header=header, contact=[
        contact('robot::right_pad::shape', 'block::link::shape', -3.),
    ]))
    assert reader.read(10.02)['normal_force_n']['block'] == {'left': 2., 'right': 3.}
    assert reader.read(10.11)['normal_force_n']['block'] == {'left': 0., 'right': 0.}
    reader.clear()
    assert reader.read(10.02)['normal_force_n']['block'] == {'left': 0., 'right': 0.}
