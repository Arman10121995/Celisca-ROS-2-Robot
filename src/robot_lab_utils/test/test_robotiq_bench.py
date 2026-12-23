"""The bench-mounted Robotiq 2F-85 (R5.8, 2026-12-23): the macro read as data, mirrored mimics, one motor."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils import robotiq_bench as bench
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world

SOURCES = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/robotiq_ros')
MACRO = 'grippers/robotiq_description/urdf/robotiq_2f_85_macro.urdf.xacro'
MULTIPLIERS = dict(right_knuckle=-1, left_inner_knuckle=1, right_inner_knuckle=-1, left_finger_tip=-1, right_finger_tip=1)


def synthetic_macro():
    """The source's shape: a control include, the caller's base joint, a knuckle and its five mimics."""
    links, joints = ['base_link', *(n+'_link' for n in ('left_knuckle', *MULTIPLIERS))], []
    for name in ('left_knuckle', *MULTIPLIERS):
        sign = MULTIPLIERS.get(name, 1)
        joints.append('<joint name="${prefix}robotiq_85_%s_joint" type="revolute"><parent link="${prefix}robotiq_85_base_link"/>'
                      '<child link="${prefix}robotiq_85_%s_link"/><axis xyz="0 -1 0"/><origin xyz="0 0 0.05" rpy="0 0 0"/>'
                      '<limit lower="%g" upper="%g" velocity="0.5" effort="50"/>%s</joint>' % (
                          name, name, min(0, .8*sign), max(0, .8*sign), '' if name == 'left_knuckle' else
                          '<mimic joint="${prefix}robotiq_85_left_knuckle_joint" multiplier="%d"/>' % sign))
    body = ''.join('<link name="${prefix}robotiq_85_%s"><inertial><mass value="0.1"/><inertia ixx="1e-4" iyy="1e-4" izz="1e-4" '
                   'ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><mesh filename="package://robotiq_description/'
                   'meshes/collision/2f_85/a.stl"/></geometry><surface><friction/></surface></collision></link>' % n for n in links)
    return ('<robot xmlns:xacro="http://wiki.ros.org/xacro" name="g"><xacro:macro name="robotiq_gripper" params="prefix parent">'
            '<xacro:include filename="$(find x)/y.xacro"/>%s<joint name="${prefix}robotiq_85_base_joint" type="fixed">'
            '<parent link="${parent}"/><child link="${prefix}robotiq_85_base_link"/></joint>%s</xacro:macro></robot>' % (
                body, ''.join(joints)))


def rotation(joint, angle):
    """Rotation of a y-axis joint about +y at *angle*."""
    return float(joint.find('axis').get('xyz').split()[1])*angle


def check_mirrored(macro_text, plain):
    """Every follower moves exactly as its source mimic does, over the whole knuckle range."""
    source = {j.get('name').replace('${prefix}', ''): j for j in ET.fromstring(macro_text).iter('joint')}
    joints = {j.get('name'): j for j in ET.fromstring(plain).findall('joint')}
    for name in bench.FOLLOWERS:
        before, after = source[name], joints[name]
        for knuckle in (0., .3, .8):
            sign = float(before.find('mimic').get('multiplier', 1))
            assert rotation(after, knuckle) == pytest.approx(rotation(before, sign*knuckle))
        assert after.find('mimic').get('multiplier') == '1' and after.find('mimic').get('joint') == bench.KNUCKLE
        assert (float(after.find('limit').get('lower')), float(after.find('limit').get('upper'))) == (0., .8)
        assert after.find('limit').get('effort') == before.find('limit').get('effort')


def test_the_macro_is_read_as_data_and_its_mimics_keep_their_motion(tmp_path):
    macro = synthetic_macro()
    plain = bench.source_urdf(macro)
    check_mirrored(macro, plain)
    assert 'surface' not in plain and 'package://' not in plain
    assert 'robotiq_85_base_joint' not in {j.get('name') for j in ET.fromstring(plain).findall('joint')}
    description = bench.bench_description(macro, tmp_path)
    assert fixed_to_world(description)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    contract = bench.articulation(description)
    adapter = URDFArticulation(contract, description, model)
    assert set(adapter.masters) == {bench.LIFT, bench.KNUCKLE} and set(adapter.couplings) == set(bench.FOLLOWERS)
    assert all(adapter.couplings[n]['mechanical'] and not adapter.couplings[n].get('passive') for n in bench.FOLLOWERS)
    assert contract['pybullet_gear_erp'] == bench.GEAR_ERP
    assert contract['isaac_joint_armature'] == {j: .005 if j in (bench.KNUCKLE, 'robotiq_85_right_knuckle_joint') else .001
                                                for j in (bench.KNUCKLE, *bench.FOLLOWERS)}
    assert contract['isaac_mechanical_mimic'] is True and adapter.grip == (bench.KNUCKLE,)
    assert contract['joints'][bench.KNUCKLE]['kd'] == pytest.approx(8*math.sqrt(bench.FINGER_EFFORT), abs=1e-6)


def test_an_unknown_macro_is_refused():
    macro = synthetic_macro()
    with pytest.raises(ValueError, match='robotiq_gripper macro'):
        bench.source_urdf(macro.replace('name="robotiq_gripper"', 'name="other"'))
    with pytest.raises(ValueError, match='does not know'):
        bench.source_urdf(macro.replace('0 0 0.05', '0 0 ${height}'))
    with pytest.raises(ValueError, match='Unexpected Robotiq mimic'):
        bench.source_urdf(macro.replace('multiplier="1"', 'multiplier="0.5"', 1))


def test_the_grasp_stays_inside_the_knuckle_range():
    assert bench.GRASP == {name: value for stage in bench.GRASP_STAGES for name, value in stage.items()}
    assert len(bench.GRASP_SECONDS) == len(bench.GRASP_STAGES) and 0. < bench.GRASP[bench.KNUCKLE] < .8


@pytest.mark.skipif(not list(SOURCES.glob('*/'+MACRO)), reason='pinned robotiq-ros checkout not provisioned')
def test_pinned_source_builds_a_valid_contract(tmp_path):
    path = next(SOURCES.glob('*/'+MACRO))
    macro = path.read_text()
    check_mirrored(macro, bench.source_urdf(macro))
    description = bench.bench_description(macro, path.parents[1])
    model = tmp_path/'robot.urdf'; model.write_text(description)
    URDFArticulation(bench.articulation(description), description, model)
    assert all(Path(m.get('filename')).is_file() for m in ET.fromstring(description).iter('mesh'))
    mass = sum(float(m.get('value')) for m in ET.fromstring(bench.source_urdf(macro)).iterfind('link/inertial/mass'))
    assert mass == pytest.approx(.9205, abs=.001)
