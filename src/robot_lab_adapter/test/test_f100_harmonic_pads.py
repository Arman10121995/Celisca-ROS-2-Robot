import math
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest

from robot_lab_adapter.gz_f100_contacts import PadFrames, PadNormalForces
from robot_lab_adapter.gz_f100_gravity import ArmGravity
from robot_lab_adapter.gz_f100_poses import ToolPose
from robot_lab_adapter.prepare_f100_harmonic import add_finger_contact_sensors, set_roller_traction


def test_measured_tool_uses_one_scene_snapshot_and_never_replays_stale_frames(monkeypatch):
    from robot_lab_adapter import gz_f100_poses

    monkeypatch.setattr(gz_f100_poses.time, 'monotonic', lambda: 10.)
    reader = ToolPose('robot', 'flange')
    half = math.sqrt(.5)
    base = SimpleNamespace(name='robot', position=SimpleNamespace(x=1., y=2., z=3.),
                           orientation=SimpleNamespace(x=0., y=0., z=half, w=half))
    tool = SimpleNamespace(name='flange', position=SimpleNamespace(x=.4, y=0., z=.3),
                           orientation=SimpleNamespace(x=half, y=0., z=0., w=half))
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=3, nsec=500000000)),
                              pose=[tool, SimpleNamespace(name='fetch_block'), base])
    reader.receive(message)
    assert reader.take(10., 3.) is None
    assert reader.take(10., 3.51)['flange'] == pytest.approx([1., 2.4, 3.3, .5, .5, .5, .5])
    reader.receive(message)
    assert reader.take(10., 3.52) is None
    reader.clear()
    assert reader.take(10., 3.5) is None
    reader.receive(message)
    assert reader.take(10.4, 3.5) is None
    for frames in ([base], [tool], [base, tool, tool]):
        message.pose = frames
        reader.receive(message)
        assert reader.take(10., 3.5) is None
    message.pose = [base, tool]
    tool.orientation.w = math.nan
    reader.receive(message)
    assert reader.take(10., 3.5) is None


def roller_model():
    model = ET.Element('model', name='f100')
    for i in range(60):
        name = f'wheel_{i // 15}_lab_roller_{i % 15 + 1}'
        model.append(ET.fromstring(f'''<link name="{name}"><collision>
            <geometry><mesh><uri>roller_collision.stl</uri></mesh></geometry>
            <surface><friction><ode><mu>0.8</mu></ode></friction></surface>
        </collision></link>'''))
        model.append(ET.fromstring(f'''<joint name="{name}_joint" type="revolute">
            <child>{name}</child><axis><xyz>1 0 0</xyz></axis></joint>'''))
    return model


def test_roller_material_requires_the_reviewed_contact_geometry():
    model = roller_model()
    model.find('joint/axis/xyz').text = '0 1 0'
    with pytest.raises(ValueError, match='roller contact'):
        set_roller_traction(model)
    model.remove(model.find('link'))
    with pytest.raises(ValueError, match='fifteen'):
        set_roller_traction(model)


@pytest.mark.parametrize('world', ['mobile_fetch_lab_f100', 'mobile_fetch_lab_f100_walled',
                                   'mobile_fetch_lab_f100_can_walled', 'nav_empty'])
def test_housing_margin_is_scoped_to_the_harmonic_fetch_world(world, tmp_path, monkeypatch):
    from robot_lab_adapter import prepare_f100_harmonic as harmonic

    monkeypatch.setattr(harmonic.subprocess, 'run', lambda *args, **kwargs: None)
    source = tmp_path / 'source.world'
    source.write_text(f'<sdf><world name="{world}"/></sdf>')
    if world == 'mobile_fetch_lab_f100_can_walled':
        from pathlib import Path
        source = Path(__file__).resolve().parents[2] / 'robot_lab_maps/maps' / world / 'worlds' / (world + '.world')
    robot = tmp_path / 'robot.sdf'
    root = ET.Element('sdf')
    model = roller_model()
    root.append(model)
    model.append(ET.fromstring('''<link name="flange">
        <collision><geometry><mesh><uri>pro_gripper_base_exact.stl</uri></mesh></geometry></collision>
        <collision><geometry><mesh><uri>finger_pad.stl</uri></mesh></geometry></collision>
    </link>'''))
    ET.ElementTree(root).write(robot)
    staged = tmp_path / 'workcell.sdf'
    harmonic.stage_display_world(source, robot, staged, (0.,) * 6)
    assert ET.parse(staged).findtext('.//physics/max_step_size') == '0.001'
    scene = ET.parse(staged)
    if world == 'mobile_fetch_lab_f100_can_walled':
        assert scene.find(".//model[@name='fetch_can']/link/collision/geometry/cylinder") is not None
        assert scene.findtext(".//model[@name='fetch_can']/plugin/odom_topic") == '/model/fetch_can/odometry_truth'
    housing, pad = scene.findall(".//link[@name='flange']/collision/geometry/mesh")
    materials = scene.findall('.//collision/surface/friction/bullet')
    assert len(materials) == (60 if world != 'nav_empty' else 0)
    assert all(float(m.findtext('friction')) == 1. and float(m.findtext('friction2')) == .2
               for m in materials)
    assert len(scene.findall(".//model[@name='f100']//friction/ode/mu")) == 60
    assert housing.get('optimization') == ('convex_hull' if world != 'nav_empty' else None)
    assert pad.get('optimization') is None
    assert scene.find(".//sensor[@type='rgbd_camera']") is None
    pose = (1.36, 0., .97, 0., 1., 0., 0.)
    if world == 'nav_empty':
        with pytest.raises(ValueError, match='pickup camera'):
            harmonic.stage_display_world(source, robot, staged, (0.,) * 6, pickup_pose=pose)
    else:
        ET.SubElement(model, 'plugin', name='ignition::gazebo::systems::Sensors')
        ET.SubElement(model, 'plugin', name='ignition::gazebo::systems::Imu')
        ET.ElementTree(root).write(robot)
        harmonic.stage_display_world(source, robot, staged, (0.,) * 6, pickup_pose=pose)
        camera_scene = ET.parse(staged)
        renderers = [p for p in camera_scene.findall('.//plugin') if p.get('name').endswith('::Sensors')]
        assert len(renderers) == 1 and renderers[0].get('filename') == 'gz-sim-sensors-system'
        assert camera_scene.find(".//plugin[@name='ignition::gazebo::systems::Imu']") is not None
        assert camera_scene.findtext(".//sensor[@type='rgbd_camera']/topic") == '/robot_lab/workcell'
        assert len(camera_scene.findall('.//collision/surface/friction/bullet')) == 60
    for hz in (400, 500, 2000):
        harmonic.stage_display_world(source, robot, staged, (0.,) * 6, physics_hz=hz)
        assert float(ET.parse(staged).findtext('.//physics/max_step_size')) == 1. / hz
    with pytest.raises(ValueError, match='physics rate'):
        harmonic.stage_display_world(source, robot, staged, (0.,) * 6, physics_hz=333)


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
    reader.frames = PadFrames({side: {'collision': f'robot::{side}_pad::shape'} for side in ('left', 'right')})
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


def test_f100_gravity_support_uses_measured_pose_and_descendant_masses():
    model = ArmGravity('''<robot name="test">
      <link name="base_footprint"/><link name="mount"/><link name="arm">
        <inertial><origin xyz=".2 0 0"/><mass value="2"/></inertial></link>
      <link name="tool"><inertial><mass value="1"/></inertial></link>
      <joint name="mount_fixed" type="fixed"><parent link="base_footprint"/><child link="mount"/></joint>
      <joint name="shoulder" type="revolute"><parent link="mount"/><child link="arm"/><axis xyz="0 1 0"/></joint>
      <joint name="tool_fixed" type="fixed"><parent link="arm"/><child link="tool"/><origin xyz=".4 0 0"/></joint>
    </robot>''', {'shoulder'})
    level = (0., 0., 0., 1.)
    assert model.torques({'shoulder': 0.}, level) == pytest.approx({'shoulder': -.8 * 9.81})
    assert model.torques({'shoulder': math.pi/2}, level) == pytest.approx({'shoulder': 0.}, abs=1e-10)
    tipped = (0., math.sqrt(.5), 0., math.sqrt(.5))
    assert model.torques({'shoulder': -math.pi/2}, tipped) == pytest.approx({'shoulder': -.8 * 9.81})


def test_contact_centers_require_exact_simultaneous_pad_frames(monkeypatch):
    from robot_lab_adapter import gz_f100_contacts
    monkeypatch.setattr(gz_f100_contacts.time, 'monotonic', lambda: 10.)
    reader = PadNormalForces.__new__(PadNormalForces)
    reader.payloads = {'can::shape': 'can'}
    reader.samples = {}
    pads = {side: {'collision': f'r::{side}_pad::shape'} for side in ('left', 'right')}
    reader.frames = PadFrames(pads)
    header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nsec=0))
    half = math.sqrt(.5)

    def pose(name, x, y, z, w):
        return SimpleNamespace(name=name, position=SimpleNamespace(x=x, y=y, z=0.),
                               orientation=SimpleNamespace(x=0., y=0., z=z, w=w))

    frames = [pose('r', 5., 4., half, half), pose('left_pad', .3, 0., half, half),
              pose('right_pad', .2, 0., 0., 1.)]
    for side, y in [('left', 4.3), ('right', 4.2)]:
        collision = pads[side]['collision']
        points = [SimpleNamespace(x=x, y=y, z=0.) for x in (5., 5.004)]
        wrenches = [SimpleNamespace(body_1_wrench=SimpleNamespace(
            force=SimpleNamespace(x=f, y=0., z=0.))) for f in (1., 3.)]
        contact = SimpleNamespace(collision1=SimpleNamespace(name=collision),
                                  collision2=SimpleNamespace(name='can::shape'), position=points, wrench=wrenches)
        reader.reader(side, collision)(SimpleNamespace(header=header, contact=[contact]))
    assert 'pad_center_m' not in reader.read(1.)
    header.stamp.nsec = 1
    reader.frames.receive(SimpleNamespace(header=header, pose=frames))
    assert 'pad_center_m' not in reader.read(1.)
    header.stamp.nsec = 0
    reader.frames.receive(SimpleNamespace(header=header, pose=frames))
    sample = reader.read(1.02)
    assert sample['pad_center_stamp_s'] == 1.
    assert sample['pad_center_m']['can']['left'] == pytest.approx([-.003, 0., 0.])
    assert sample['pad_center_m']['can']['right'] == pytest.approx([0., -.003, 0.])
    assert 'pad_center_m' not in reader.read(1.1)
    reader.clear()
    assert 'pad_center_m' not in reader.read(1.)
