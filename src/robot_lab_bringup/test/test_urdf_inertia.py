"""Welded root inertia survives empty URDF frame roots and fixed sensor mounts."""
import math

import pytest
from robot_lab_utils.urdf_inertia import fixed_root_inertial
from robot_lab_utils.urdf_inertia import bullet_frame_inertials, bullet_source_mass, isaac_source_mass
import xml.etree.ElementTree as ET


def test_bullet_empty_frames_retain_names_and_real_source_inertias():
    source='''<robot name="test"><link name="root"/><link name="body">
      <inertial><mass value="2"/><inertia ixx=".1" iyy=".2" izz=".3"/></inertial></link>
      <link name="imu"/><joint name="mount" type="fixed"><parent link="root"/><child link="body"/></joint>
      <joint name="sensor" type="fixed"><parent link="body"/><child link="imu"/></joint></robot>'''
    before=ET.fromstring(source);after=ET.fromstring(bullet_frame_inertials(source))
    assert [e.get('name') for e in after.findall('link')]==['root','body','imu']
    assert float(after.find("link[@name='root']/inertial/mass").get('value'))==1e-6
    assert float(after.find("link[@name='imu']/inertial/mass").get('value'))==0.
    assert ET.canonicalize(ET.tostring(before.find("link[@name='body']/inertial"),encoding='unicode'),strip_text=True)==ET.canonicalize(ET.tostring(after.find("link[@name='body']/inertial"),encoding='unicode'),strip_text=True)


def test_bullet_world_anchor_root_stays_static():
    source='''<robot name="bench"><link name="world"/><link name="post">
      <inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1"/></inertial></link>
      <link name="ee_link"/><joint name="mount" type="fixed"><parent link="world"/><child link="post"/></joint>
      <joint name="frame" type="fixed"><parent link="post"/><child link="ee_link"/></joint></robot>'''
    after=ET.fromstring(bullet_frame_inertials(source))
    # Bullet loads an empty 'world' root as a static anchor; a positive mass would set the welded robot free.
    assert after.find("link[@name='world']/inertial") is None
    assert float(after.find("link[@name='ee_link']/inertial/mass").get('value'))==0.


def test_bullet_missing_geometry_inertia_is_not_silently_invented():
    with pytest.raises(ValueError,match='geometry'):
        bullet_frame_inertials('<robot><link name="body"><collision/></link></robot>')


MIXED='''<robot name="mixed"><link name="root"/><link name="body">
      <inertial><mass value="2"/><inertia ixx=".1" iyy=".2" izz=".3"/></inertial></link>
      <link name="cover"><collision><geometry><box size=".2 .2 .1"/></geometry></collision></link>
      <link name="finger"><visual><geometry><box size=".1 .1 .1"/></geometry></visual></link>
      <joint name="mount" type="fixed"><parent link="root"/><child link="body"/></joint>
      <joint name="screws" type="fixed"><parent link="body"/><child link="cover"/><origin xyz="0 0 -.1"/></joint>
      <joint name="hinge" type="continuous"><parent link="body"/><child link="finger"/><axis xyz="0 0 1"/></joint></robot>'''


def test_source_mass_default_zeroes_fixed_links_and_reports_movable_ones():
    text,kept=bullet_source_mass(MIXED)
    mass={e.get('name'):e.find('inertial/mass') for e in ET.fromstring(text).findall('link')}
    assert float(mass['root'].get('value'))==1e-6 and float(mass['cover'].get('value'))==0.
    assert kept==['finger'] and mass['finger'] is None
    # Without any authored mass on the root's component the root keeps Bullet's default.
    bare='<robot name="r"><link name="root"/><link name="arm"/><joint name="j" type="revolute"><parent link="root"/><child link="arm"/></joint></robot>'
    assert bullet_source_mass(bare)==(bare,['root','arm'])


def test_isaac_source_mass_weighs_only_the_fixed_links_physx_would_invent():
    shaped=MIXED.replace('<link name="root"/>','<link name="root"><visual><geometry><box size=".1 .1 .1"/></geometry></visual></link>')
    links={e.get('name'):e.find('inertial/mass') for e in ET.fromstring(isaac_source_mass(shaped)).findall('link')}
    assert [float(links[n].get('value')) for n in ('root','body','cover')]==[1e-4,2.,1e-4]
    assert links['finger'] is None
    # Without shapes Isaac makes no body, so an inertial would add one.
    assert ET.fromstring(isaac_source_mass(MIXED)).find("link[@name='root']/inertial") is None


def test_a_massless_fixed_cover_still_carries_the_robot_in_bullet(tmp_path):
    p=pytest.importorskip('pybullet')
    path=tmp_path/'mixed.urdf';path.write_text(bullet_source_mass(MIXED)[0])
    client=p.connect(p.DIRECT)
    try:
        ground=p.createMultiBody(0,p.createCollisionShape(p.GEOM_BOX,halfExtents=[1,1,.1],physicsClientId=client),
                                 basePosition=[0,0,-.1],physicsClientId=client)
        robot=p.loadURDF(str(path),[0,0,.16],flags=p.URDF_USE_INERTIA_FROM_FILE,physicsClientId=client)
        p.setGravity(0,0,-9.81,physicsClientId=client)
        total=sum(p.getDynamicsInfo(robot,i,physicsClientId=client)[0] for i in range(-1,p.getNumJoints(robot,physicsClientId=client)))
        assert total==pytest.approx(3.,abs=1e-5)
        for _ in range(480):p.stepSimulation(physicsClientId=client)
        assert p.getBasePositionAndOrientation(robot,physicsClientId=client)[0][2]==pytest.approx(.15,abs=.003)
        force=sum(c[9] for c in p.getContactPoints(robot,ground,physicsClientId=client))
        assert force==pytest.approx(3*9.81,rel=.05)
    finally:
        p.disconnect(client)


def test_rotated_fixed_child_and_parallel_axis_preserve_root_component_only():
    source=f'''<robot name="test"><link name="footprint"/><link name="base">
      <inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1"/></inertial></link>
      <joint name="root_mount" type="fixed"><parent link="footprint"/><child link="base"/></joint>
      <link name="sensor"><inertial><mass value="2"/><inertia ixx=".2" iyy=".3" izz=".4"/></inertial></link>
      <joint name="sensor_mount" type="fixed"><parent link="base"/><child link="sensor"/><origin xyz="1 0 0" rpy="0 0 {math.pi/2}"/></joint>
      <link name="wheel"><inertial><mass value="100"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
      <joint name="drive" type="continuous"><parent link="base"/><child link="wheel"/></joint></robot>'''
    result=fixed_root_inertial(source)
    assert float(result['mass'])==pytest.approx(3.)
    assert list(map(float,result['pos'].split()))==pytest.approx([2/3,0.,0.])
    assert list(map(float,result['fullinertia'].split()))==pytest.approx([.4,.3+2/3,.5+2/3,0.,0.,0.])
