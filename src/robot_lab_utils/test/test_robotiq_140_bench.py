"""The Robotiq 2F-140 (R5.7, 2026-12-26): nested macros read as data, pads folded in, mirrored mimics, one motor."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils import robotiq_140_bench as bench
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world

SOURCES = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/robotiq_industrial')
FOLDER = 'robotiq_2f_140_gripper_visualization'
FILES = ('robotiq_arg2f_140_model_macro.xacro', 'robotiq_arg2f.xacro')
MIMICS = dict(right_outer_knuckle=-1, left_inner_knuckle=-1, right_inner_knuckle=-1, left_inner_finger=1, right_inner_finger=1)
HEAD = '<?xml version="1.0"?><robot xmlns:xacro="http://ros.org/wiki/xacro">%s</robot>'


def link(name, inertial=True):
    mesh = '<geometry><mesh filename="package://%s/meshes/a.stl"/></geometry><material name="m"/>' % FOLDER
    mass = '<inertial><mass value="0.1"/><inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial>'
    return '<link name="${prefix}%s">%s<visual>%s</visual><collision>%s</collision></link>' % (name, mass*inertial, mesh, mesh)


def synthetic_macros():
    """The source's shape: a finger macro called per side from the gripper macro, and an included base link."""
    joints = ''.join(
        '<joint name="${prefix}%s_joint" type="revolute"><parent link="${prefix}robotiq_arg2f_base_link"/>'
        '<child link="${prefix}%s"/><origin xyz="0 ${0.03 * 2} 0.05" rpy="${pi / 2 + .725} 0 0"/><axis xyz="1 0 0"/>'
        '<limit lower="%s" upper="%s" velocity="2.0" effort="1000"/><mimic joint="${prefix}finger_joint" multiplier="%d"/></joint>'
        % (name, name, *(('-0.725', '0.725') if sign < 0 else ('-0.8757', '0.8757')), sign) for name, sign in MIMICS.items())
    pad = ('<xacro:macro name="pad" params="prefix fingerprefix"><link name="${prefix}${fingerprefix}_inner_finger_pad">'
           '<visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><box size="0.027 0.065 0.0075"/></geometry><material name="p"/></visual>'
           '<collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><box size="0.03 0.07 0.0075"/></geometry></collision></link>'
           '<joint name="${prefix}${fingerprefix}_pad_joint" type="fixed"><origin xyz="0 ${0.09 / 2} -0.02" rpy="0 0 0"/>'
           '<parent link="${prefix}${fingerprefix}_inner_finger"/><child link="${prefix}${fingerprefix}_inner_finger_pad"/></joint></xacro:macro>')
    gripper = ('<xacro:macro name="robotiq_arg2f_140" params="prefix"><xacro:robotiq_arg2f_base_link prefix="${prefix}"/>%s'
               '<joint name="${prefix}finger_joint" type="revolute"><parent link="${prefix}robotiq_arg2f_base_link"/>'
               '<child link="${prefix}left_outer_knuckle"/><origin xyz="0 -0.03 0.05" rpy="0 0 0"/><axis xyz="-1 0 0"/>'
               '<limit lower="0" upper="0.7" velocity="2.0" effort="1000"/></joint>%s'
               '<xacro:pad prefix="${prefix}" fingerprefix="left"/><xacro:pad prefix="${prefix}" fingerprefix="right"/>'
               '<xacro:robotiq_arg2f_transmission prefix="${prefix}"/></xacro:macro>') % (
                   ''.join(map(link, ('left_outer_knuckle', *MIMICS))), joints)
    base = '<xacro:macro name="robotiq_arg2f_base_link" params="prefix">%s</xacro:macro>' % link('robotiq_arg2f_base_link')
    return HEAD % (pad+gripper)+'\n'+HEAD % base


def motion(joint, angle):
    """Rotation of an x-axis joint about +x at *angle*."""
    return float(joint.find('axis').get('xyz').split()[0])*angle


def test_the_macros_are_read_as_data_and_the_mimics_keep_their_motion(tmp_path):
    macros = synthetic_macros()
    plain = bench.source_urdf(macros)
    joints = {j.get('name'): j for j in ET.fromstring(plain).findall('joint')}
    assert set(joints) == {bench.KNUCKLE, *bench.FOLLOWERS} and 'package://' not in plain and '${' not in plain
    for name, sign in MIMICS.items():
        after = joints[bench.PREFIX+name+'_joint']
        assert motion(after, .5) == pytest.approx(sign*.5)
        assert after.find('mimic').get('multiplier') == '1' and after.find('mimic').get('joint') == bench.KNUCKLE
        assert after.find('origin').get('xyz').split()[1] == '0.06'
        assert float(after.find('origin').get('rpy').split()[0]) == pytest.approx(math.pi/2+.725)
    description = bench.bench_description(macros, tmp_path)
    assert fixed_to_world(description)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    contract = bench.articulation(description)
    adapter = URDFArticulation(contract, description, model)
    assert set(adapter.masters) == {bench.LIFT, bench.KNUCKLE} and set(adapter.couplings) == set(bench.FOLLOWERS)
    assert adapter.grip == (bench.KNUCKLE,) and contract['joints'][bench.KNUCKLE]['effort'] == bench.FINGER_EFFORT
    assert contract['isaac_joint_armature'] == bench.ISAAC_ARMATURE


def test_the_massless_pads_become_part_of_the_fingers():
    links = {e.get('name'): e for e in ET.fromstring(bench.source_urdf(synthetic_macros())).findall('link')}
    assert not any(name.endswith('_pad') for name in links)
    for finger in bench.PADS:
        shapes = [s for s in links[finger] if s.find('geometry/box') is not None]
        assert [s.tag for s in shapes] == ['visual', 'collision']
        assert all([float(v) for v in s.find('origin').get('xyz').split()] == [0., .045, -.02] for s in shapes)


def test_an_unknown_macro_file_is_refused():
    macros = synthetic_macros()
    with pytest.raises(ValueError, match='Expected the robotiq_arg2f_140 macro'):
        bench.source_urdf(macros.replace('name="robotiq_arg2f_140"', 'name="other"'))
    with pytest.raises(ValueError, match='unknown macro'):
        bench.source_urdf(macros.replace('<xacro:pad ', '<xacro:cushion '))
    with pytest.raises(ValueError, match='does not know'):
        bench.source_urdf(macros.replace('${0.03 * 2}', "${__import__('os')}"))
    with pytest.raises(ValueError, match='does not know'):
        bench.source_urdf(macros.replace('${0.03 * 2}', '${height}'))
    with pytest.raises(ValueError, match='Unexpected parameters'):
        bench.source_urdf(macros.replace('fingerprefix="left"', 'side="left"'))
    with pytest.raises(ValueError, match='finger pad'):
        bench.source_urdf(macros.replace('-0.02" rpy="0 0 0"', '-0.02" rpy="0 0 1"'))


@pytest.mark.skipif(not list(SOURCES.glob('*/'+FOLDER)), reason='pinned ROS-Industrial robotiq checkout not provisioned')
def test_pinned_source_builds_a_valid_contract(tmp_path):
    folder = next(SOURCES.glob('*/'+FOLDER))
    text = '\n'.join((folder/'urdf'/name).read_text() for name in FILES)
    description = bench.bench_description(text, folder)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    URDFArticulation(bench.articulation(description), description, model)
    assert all(Path(m.get('filename')).is_file() for m in ET.fromstring(description).iter('mesh'))
    masses = [float(m.get('value')) for m in ET.fromstring(bench.source_urdf(text)).iterfind('link/inertial/mass')]
    assert len(masses) == 9 and sum(masses) == pytest.approx(.3638, abs=.001)
