"""The Stretch 3 URDF adapter: declared lab changes and the articulation contract."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from robot_lab_utils import stretch_source
from robot_lab_utils.urdf_articulation import URDFArticulation

SOURCE = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/hello_robot_stretch_urdf/'
              'c8c6e27e1f87db126118049f22611399253cbe2b')/stretch_source.ENTRY
pytestmark = pytest.mark.skipif(not SOURCE.is_file(), reason='pinned stretch_urdf checkout not provisioned')


def portable():
    root = ET.fromstring(SOURCE.read_text())
    sensors = stretch_source.portable_description(root)
    drive, articulation = stretch_source.contracts(root)
    for mesh in root.iter('mesh'):
        mesh.set('filename', str((SOURCE.parent/mesh.get('filename')).resolve(strict=True)))
    return root, sensors, drive, articulation


def test_collisions_and_caster_are_the_declared_lab_geometry():
    root, _, _, _ = portable()
    for name, side in (('link_left_wheel', -1), ('link_right_wheel', 1)):
        (collision,) = root.findall("link[@name='%s']/collision" % name)
        cylinder = collision.find('geometry/cylinder')
        assert float(cylinder.get('radius')) == stretch_source.WHEEL_RADIUS and float(cylinder.get('length')) == .025
        assert math.isclose(float(collision.find('origin').get('xyz').split()[2]), side*.0125)
    (base,) = root.findall("link[@name='base_link']/collision")
    centre = [float(v) for v in base.find('origin').get('xyz').split()]
    size = [float(v) for v in base.find('geometry/box').get('size').split()]
    assert math.isclose(centre[2]-size[2]/2, stretch_source.BASE_BOTTOM_M, abs_tol=1e-5)
    assert math.isclose(centre[2]+size[2]/2, .171, abs_tol=1e-5)
    friction = root.find("gazebo[@reference='caster_link']")
    assert friction.findtext('mu1') == '0' and friction.findtext('mu2') == '0'
    assert all(material.get('name') for material in root.iter('material'))
    assert not [mesh for mesh in root.iter('mesh') if mesh.get('filename').endswith('.dae')]
    for name in stretch_source.FINGERS:
        limit = root.find("joint[@name='%s']/limit" % name)
        assert (float(limit.get('lower')), float(limit.get('upper'))) == (-.6, .6)


def test_contract_couples_telescope_and_fingers(tmp_path):
    root, sensors, drive, articulation = portable()
    text = ET.tostring(root, encoding='unicode')
    (tmp_path/'robot.urdf').write_text(text)
    contract = URDFArticulation(articulation, text, tmp_path/'robot.urdf')
    assert set(contract.masters) == set(stretch_source.SERVOS)
    assert {name: c['joint'] for name, c in contract.couplings.items()} == dict(
        joint_arm_l2='joint_arm_l3', joint_arm_l1='joint_arm_l3', joint_arm_l0='joint_arm_l3',
        joint_gripper_finger_left='joint_gripper_finger_right')
    assert contract.joints['joint_arm_l0']['upper'] == .13
    # The zero pose points the gripper out beside the base; the plants spawn the stow posture,
    # with the telescope's followers where its master puts them.
    assert contract.spawn_positions == dict(stretch_source.HOME, joint_arm_l2=0., joint_arm_l1=0., joint_arm_l0=0.)
    assert articulation['base_motion_limits'] == [.025, .1]
    assert contract.grip_squeeze == .012
    assert drive['wheel_separation'] == .3153 and math.isclose(drive['pybullet_expected_mass_kg'], 24.7894446, abs_tol=1e-6)
    assert sensors['laser_link_name'] == 'laser' and sensors['imu_link_name'] == 'base_imu'
    # The gripper D405 is the wrist camera, on its source frames.
    assert sensors['wrist_camera_optical_frame'] == 'gripper_camera_color_optical_frame'
    assert sensors['wrist_camera_width'] == 424 and sensors['wrist_camera_near'] == .07
    # Open/Close presets inside the stroke; the GUI's jaw opening converts both ways.
    from robot_lab_utils.urdf_articulation import grip_aperture_interpolate, grip_aperture_samples
    aperture = grip_aperture_samples(articulation, 'joint_gripper_finger_right')
    assert articulation['grip_presets'] == {'joint_gripper_finger_right': {'open': .4, 'close': .02}}
    assert math.isclose(grip_aperture_interpolate(.04, aperture, by_gap=True), .1+.05*(.04-.0352)/(.0539-.0352))
    # Menagerie rubber pads on both fingertips.
    for name in stretch_source.FINGERTIPS:
        (box,) = root.findall("link[@name='%s']/collision/geometry/box" % name)
        assert box.get('size') == '0.04 0.04 0.02'
        assert root.find("link[@name='%s']/collision/origin" % name).get('rpy') == '0 0.3169 0'
        assert root.find("gazebo[@reference='%s']/mu1" % name).text == '2'


def test_changed_upstream_fingers_are_refused():
    root = ET.fromstring(SOURCE.read_text())
    root.find("joint[@name='joint_gripper_finger_left']/limit").set('upper', '0.5')
    with pytest.raises(ValueError, match='finger limits changed upstream'):
        stretch_source.portable_description(root)
