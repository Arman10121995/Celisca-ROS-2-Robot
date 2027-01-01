"""Published descriptions must remain loadable away from their source folder."""
from pathlib import Path
import sys
import json
import xml.etree.ElementTree as ET
from urllib.parse import unquote, urlparse

import numpy as np
import pytest

SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / 'robot_lab_utils'))
from robot_lab_utils.robot_description import load_description, resolve_relative_assets
from robot_lab_utils.gazebo_display import (
    add_display_plugins, balance_inertias, box_collisions, hold_command_topic, mechanical_groups, wheel_slip)


def test_h1_resources_are_absolute_and_exist():
    path = SRC / 'robot_lab_robots/unitree/h1_2_description/h1_2.urdf'
    root = ET.fromstring(load_description(path))
    meshes = root.findall('.//mesh')
    assert len(meshes) > 20
    for mesh in meshes:
        uri = urlparse(mesh.get('filename'))
        assert uri.scheme == 'file'
        assert Path(unquote(uri.path)).is_file()
    assert root.find("link[@name='pelvis']") is not None


def test_resource_with_spaces_and_missing_resource(tmp_path):
    (tmp_path / 'leg mesh.stl').write_text('solid leg\nendsolid leg\n')
    urdf = '<robot><link name="base"><visual><geometry><mesh filename="leg mesh.stl"/></geometry></visual></link></robot>'
    resolved = resolve_relative_assets(urdf, tmp_path / 'robot.urdf')
    assert '%20' in resolved
    with pytest.raises(ValueError, match='does not exist'):
        resolve_relative_assets(urdf.replace('leg mesh', 'missing'), tmp_path / 'robot.urdf')


def test_passive_gazebo_preview_disables_gravity_only_when_held():
    urdf = '<robot name="test"><link name="base"/><link name="leg"/></robot>'
    held = ET.fromstring(add_display_plugins(urdf, hold=True))
    assert {b.get('reference') for b in held.findall('gazebo') if b.findtext('gravity') == 'false'} == {'base', 'leg'}
    assert 'gravity' not in add_display_plugins(urdf, hold=False)


def test_display_hold_topics_are_bridgeable_and_cover_mimic_joints():
    from rclpy.validate_topic_name import validate_topic_name
    urdf = ('<robot name="test"><link name="base"/><link name="a"/><link name="b"/>'
            '<joint name="finger1" type="prismatic"><parent link="base"/><child link="a"/></joint>'
            '<joint name="finger2" type="prismatic"><parent link="base"/><child link="b"/>'
            '<mimic joint="finger1"/></joint></robot>')
    plugins = ET.fromstring(add_display_plugins(urdf, hold=True, model_name='arm-1')).findall('gazebo/plugin')
    held = {p.findtext('joint_name'): p.findtext('topic') for p in plugins if p.findtext('joint_name')}
    assert held == {'finger1': hold_command_topic('arm-1', 'finger1'), 'finger2': hold_command_topic('arm-1', 'finger2')}
    for topic in held.values():
        validate_topic_name(topic)
    assert hold_command_topic('arm-1', '2nd joint') == '/model/arm_1/joint/j2nd_joint/cmd_pos'
    # Without a model name: Gazebo's default topics and no mimic hold, as before.
    plain = ET.fromstring(add_display_plugins(urdf, hold=True)).findall('gazebo/plugin')
    assert [p.findtext('joint_name') for p in plain if p.findtext('joint_name')] == ['finger1']
    assert all(p.find('topic') is None for p in plain)


def test_mechanically_coupled_joints_share_one_gazebo_servo():
    urdf = ('<robot name="test"><link name="base"/><link name="a"/><link name="b"/><link name="c"/>'
            '<joint name="arm" type="revolute"><parent link="base"/><child link="c"/></joint>'
            '<joint name="f1" type="prismatic"><parent link="c"/><child link="a"/></joint>'
            '<joint name="f2" type="prismatic"><parent link="c"/><child link="b"/></joint></robot>')
    contract = dict(joints=dict(arm=dict(max_velocity=.3), f1=dict(max_velocity=.025)),
                    couplings=dict(f2=dict(joint='f1', multiplier=-1., offset=.01, mechanical=True)))
    assert mechanical_groups(contract) == {}  # opt-in
    groups = mechanical_groups(dict(contract, gazebo_mechanical_coupling=True))
    assert groups == dict(f1=dict(max_speed=.05, followers=dict(f2=(-1., .01))))
    # The launch passes the groups as JSON.
    held = ET.fromstring(add_display_plugins(urdf, hold=True, model_name='arm', groups=json.loads(json.dumps(groups)),
                                             coupled_library='/lib/coupled.so')).findall('gazebo/plugin')
    servos = [p.findtext('joint_name') for p in held if p.get('name').endswith('JointPositionController')]
    assert servos == ['arm']
    coupled = [p for p in held if p.get('name') == 'robot_lab::CoupledJoints']
    assert len(coupled) == 1 and coupled[0].findtext('topic') == hold_command_topic('arm', 'f1')
    assert float(coupled[0].findtext('stop_margin')) == .0005  # held off the joint stops
    assert coupled[0].findtext('follower/joint_name') == 'f2' and float(coupled[0].findtext('follower/multiplier')) == -1.
    with pytest.raises(ValueError, match='library'):
        add_display_plugins(urdf, hold=True, model_name='arm', groups=groups)


def test_smooth_servo_contracts_drive_every_position_joint_with_a_finite_gain():
    urdf = ('<robot name="test"><link name="base"/><link name="a"/><link name="b"/>'
            '<joint name="arm" type="revolute"><parent link="base"/><child link="a"/></joint>'
            '<joint name="f1" type="prismatic"><parent link="a"/><child link="b"/></joint></robot>')
    contract = dict(joints=dict(arm=dict(mode='position', max_velocity=.35), f1=dict(mode='position', max_velocity=.025),
                                wheel=dict(mode='velocity', max_velocity=1.)))
    assert mechanical_groups(contract) == {}  # opt-in
    groups = mechanical_groups(dict(contract, gazebo_smooth_servo=True))
    assert groups == dict(arm=dict(max_speed=.7, followers={}), f1=dict(max_speed=.05, followers={}))
    held = ET.fromstring(add_display_plugins(urdf, hold=True, model_name='arm', groups=groups,
                                             coupled_library='/lib/coupled.so')).findall('gazebo/plugin')
    assert not [p for p in held if p.get('name').endswith('JointPositionController')]
    servos = [p for p in held if p.get('name') == 'robot_lab::CoupledJoints']
    assert [p.findtext('topic') for p in servos] == [hold_command_topic('arm', name) for name in ('arm', 'f1')]
    assert all(float(p.findtext('p_gain')) == 20. and p.find('stop_margin') is None for p in servos)


def test_contract_effort_caps_only_the_coupled_joints():
    urdf = ('<robot name="test"><link name="base"/><link name="a"/><link name="b"/><link name="c"/>'
            '<joint name="arm" type="revolute"><parent link="base"/><child link="c"/><limit effort="87"/></joint>'
            '<joint name="f1" type="revolute"><parent link="c"/><child link="a"/><limit effort="1000"/></joint>'
            '<joint name="f2" type="revolute"><parent link="c"/><child link="b"/><limit effort="2"/></joint></robot>')
    contract = dict(joints=dict(arm=dict(mode='position', max_velocity=.3, effort=20.),
                                f1=dict(mode='position', max_velocity=.35, effort=4.)),
                    couplings=dict(f2=dict(joint='f1', mechanical=True)),
                    gazebo_mechanical_coupling=True, gazebo_smooth_servo=True)

    def efforts(groups):
        held = ET.fromstring(add_display_plugins(urdf, hold=True, model_name='arm', coupled_library='/lib/coupled.so',
                                                 groups=json.loads(json.dumps(groups))))
        return [float(limit.get('effort')) for limit in held.iter('limit')]

    assert 'effort' not in mechanical_groups(contract)['f1']  # opt-in
    assert efforts(mechanical_groups(contract)) == [87., 1000., 2.]
    groups = mechanical_groups(dict(contract, gazebo_contract_effort=True))
    assert groups['f1']['effort'] == 4. and 'effort' not in groups['arm']
    assert efforts(groups) == [87., 4., 2.]  # never raised
    with pytest.raises(ValueError, match='gazebo_contract_effort'):
        mechanical_groups(dict(contract, gazebo_contract_effort=True, couplings={}))


def test_grip_torsion_is_an_opt_in_of_coupled_finger_pairs():
    contract = dict(joints=dict(f1=dict(mode='position', max_velocity=.025)), gazebo_mechanical_coupling=True,
                    couplings=dict(f2=dict(joint='f1', mechanical=True)))
    assert 'grip_torsion' not in mechanical_groups(contract)['f1']
    groups = mechanical_groups(dict(contract, gazebo_grip_torsion=.005))
    assert groups['f1']['grip_torsion'] == .005
    held = ET.fromstring(add_display_plugins('<robot name="test"></robot>', hold=True, model_name='arm', groups=groups,
                                             coupled_library='/lib/coupled.so'))
    assert float(held.findtext('.//plugin/grip_torsion')) == .005
    assert held.find('.//plugin/grip_closing') is None
    # The UMI's slides close towards higher positions.
    up = mechanical_groups(dict(contract, gazebo_grip_torsion=.005, gazebo_grip_closes_up=True))
    held = ET.fromstring(add_display_plugins('<robot name="test"></robot>', hold=True, model_name='arm', groups=up,
                                             coupled_library='/lib/coupled.so'))
    assert float(held.findtext('.//plugin/grip_closing')) == 1.
    # A two-armed robot's grippers each get it (the YuMi).
    both = dict(contract, gazebo_grip_torsion=.005, joints=dict(contract['joints'], g1=contract['joints']['f1']),
                couplings=dict(contract['couplings'], g2=dict(joint='g1', mechanical=True)))
    assert {name: group['grip_torsion'] for name, group in mechanical_groups(both).items()} == dict(f1=.005, g1=.005)
    for wrong in (dict(contract, gazebo_grip_torsion=0.), dict(contract, gazebo_grip_torsion=.005, couplings={}),
                  dict(both, couplings=dict(both['couplings'], f3=dict(joint='f1', mechanical=True)))):
        with pytest.raises(ValueError, match='gazebo_grip_torsion'):
            mechanical_groups(wrong)


def test_grip_torsion_takes_a_linkage_grippers_pads_from_the_overlay():
    knuckle = dict(mode='position', max_velocity=.35, effort=4., lower=0., upper=.7)
    contract = dict(joints=dict(knuckle=knuckle), gazebo_mechanical_coupling=True, gazebo_grip_torsion=.005,
                    couplings={name: dict(joint='knuckle', mechanical=True) for name in ('a', 'b', 'c')},
                    grip_aperture=dict(knuckle=[[0., .12], [.3, .08], [.6, .02]]),
                    gazebo_grip_pads=dict(links=['left', 'right'], axis=[0, 0, 1]))
    group = mechanical_groups(contract)['knuckle']
    assert group['grip_closing'] == 1 and group['grip_force'] == pytest.approx(4./.2)  # the gap's steepest part
    held = ET.fromstring(add_display_plugins('<robot name="test"></robot>', hold=True, model_name='arm',
                                             groups=json.loads(json.dumps(dict(knuckle=group))),
                                             coupled_library='/lib/coupled.so'))
    plugin = held.find('.//plugin[@name="robot_lab::CoupledJoints"]')
    assert [pad.text for pad in plugin.findall('grip_pad')] == ['left', 'right']
    assert plugin.findtext('grip_axis') == '0 0 1' and float(plugin.findtext('grip_force')) == pytest.approx(20.)
    opens = dict(contract, grip_aperture=dict(knuckle=[[0., .02], [.3, .08]]))
    assert mechanical_groups(opens)['knuckle']['grip_closing'] == -1
    for wrong in (dict(gazebo_grip_pads=None), dict(grip_aperture=None),
                  dict(grip_aperture=dict(knuckle=[[0., .1], [.1, .12], [.2, .05]])),
                  dict(gazebo_grip_pads=dict(links=['left'], axis=[0, 0, 1])),
                  dict(gazebo_grip_pads=dict(links=['left', 'right'], axis=[0, 0, 0]))):
        with pytest.raises(ValueError, match='gazebo_grip'):
            mechanical_groups(dict(contract, **wrong))


def test_symmetric_grip_moves_two_separate_channels_as_one_group():
    finger = dict(mode='position', lower=0., upper=.05, max_velocity=.05)
    contract = dict(joints=dict(left=finger, right=dict(finger)), grip_joints=['left', 'right'], gazebo_smooth_servo=True)
    assert mechanical_groups(contract)['right']['followers'] == {}  # opt-in
    assert mechanical_groups(dict(contract, gazebo_symmetric_grip=True)) == dict(
        left=dict(max_speed=.1, followers=dict(right=(1., 0.))))
    for wrong in (dict(grip_joints=['left']), dict(grip_joints=['left', 'left']),
                  dict(joints=dict(left=finger, right=dict(finger, upper=.04)))):
        with pytest.raises(ValueError, match='gazebo_symmetric_grip'):
            mechanical_groups(dict(contract, gazebo_symmetric_grip=True, **wrong))


def test_only_impossible_inertias_are_made_valid_for_gazebo():
    import numpy as np
    link = '<link name="%s"><inertial><mass value="1"/><inertia ixx="%g" iyy="%g" izz="%g" ixy="%g" ixz="0" iyz="0"/></inertial></link>'
    sound = '<robot name="arm">%s</robot>' % (link % ('box', .01, .02, .025, .001))
    assert balance_inertias(sound) == (sound, {})
    # The published fer_link4: 0.00368 + 0.00796 < 0.01274.
    urdf, added = balance_inertias(sound.replace('</robot>', link % ('fer_link4', .00368, .00796, .01274, 0.) + '</robot>'))
    assert added == {'fer_link4': pytest.approx(.0011, rel=1e-4)}
    root = ET.fromstring(urdf)
    values = {l.get('name'): [float(l.find('inertial/inertia').get(k)) for k in ('ixx', 'iyy', 'izz')] for l in root}
    assert values['box'] == [.01, .02, .025]
    assert values['fer_link4'][0] + values['fer_link4'][1] > values['fer_link4'][2]
    np.testing.assert_allclose(np.subtract(values['fer_link4'], [.00368, .00796, .01274]), .0011, rtol=1e-4)


def test_a_joint_whose_range_excludes_zero_starts_at_its_home_in_gazebo():
    contract = dict(joints=dict(elbow=dict(mode='position', lower=-3.07, upper=-.07, max_velocity=.35),
                                wrist=dict(mode='position', lower=-2., upper=2., max_velocity=.35)),
                    home=dict(elbow=-2.356, wrist=.785), gazebo_smooth_servo=True)
    groups = mechanical_groups(contract)
    assert groups['elbow']['initial'] == -2.356 and 'initial' not in groups['wrist']
    assert mechanical_groups(dict(contract, spawn_at_home=True))['wrist']['initial'] == .785
    held = ET.fromstring(add_display_plugins('<robot name="test"></robot>', hold=True, model_name='arm', groups=groups,
                                             coupled_library='/lib/coupled.so'))
    assert [float(e.text) for e in held.iter('initial_position')] == [-2.356]


def test_box_collisions_keep_the_mesh_extent_and_leave_the_visual(tmp_path):
    mesh = tmp_path / 'pad.stl'
    points = [(0, 0, 0), (.01, 0, 0), (0, .02, 0), (0, 0, .06)]
    faces = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]
    mesh.write_text('solid pad\n' + ''.join(
        'facet normal 0 0 0\nouter loop\n%sendloop\nendfacet\n' % ''.join('vertex %g %g %g\n' % points[i] for i in face)
        for face in faces) + 'endsolid pad\n')
    geometry = '<geometry><mesh filename="%s"/></geometry>' % mesh
    urdf = ('<robot name="test"><link name="finger"><visual>%s</visual><collision><origin xyz="1 0 0" rpy="0 0 %.12f"/>%s'
            '</collision></link><link name="bare"/></robot>' % (geometry, np.pi / 2, geometry))
    assert box_collisions(urdf, []) == urdf
    link = ET.fromstring(box_collisions(urdf, ['finger'])).find('link')
    assert link.find('visual/geometry/mesh') is not None and link.find('collision/geometry/mesh') is None
    assert [float(v) for v in link.find('collision/geometry/box').get('size').split()] == pytest.approx([.01, .02, .06])
    # The mesh's centre (5, 10, 30) mm, turned with the collision frame.
    assert [float(v) for v in link.find('collision/origin').get('xyz').split()] == pytest.approx([.99, .005, .03])
    assert float(link.find('collision/origin').get('rpy').split()[2]) == pytest.approx(np.pi / 2)
    for name in ('bare', 'missing'):
        with pytest.raises(ValueError):
            box_collisions(urdf, [name])


def test_skid_steer_wheels_slip_in_their_contact_surface():
    text = ('<robot name="r"><link name="a"/><link name="b"/><link name="base"/>'
            '<joint name="ja" type="continuous"><parent link="base"/><child link="a"/></joint>'
            '<joint name="jb" type="continuous"><parent link="base"/><child link="b"/></joint>'
            '<gazebo reference="a"><material>Black</material></gazebo>'
            '<gazebo reference="a"><mu1>1.0</mu1><mu2>0.5</mu2></gazebo></robot>')
    assert wheel_slip(text, [], 0) == text
    root = ET.fromstring(wheel_slip(text, ['ja', 'jb'], .001))
    surface = 'collision/surface/friction/ode/slip2'
    assert [(b.get('reference'), b.findtext('mu1'), b.findtext(surface)) for b in root.findall('gazebo')] == [
        ('a', None, None), ('a', '1.0', '0.001'), ('b', None, '0.001')]
    for joints, slip in ((['missing'], .001), (['ja'], 0.), (['ja'], 2.)):
        with pytest.raises(ValueError, match='gazebo_wheel_slip'):
            wheel_slip(text, joints, slip)
