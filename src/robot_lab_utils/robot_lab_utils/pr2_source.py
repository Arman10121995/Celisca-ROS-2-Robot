"""Willow Garage PR2 (ankurhanda/robot-assets) as a driven two-arm robot.

The PR2 stands on four casters. Each is steered by its own motor and carries
two driven wheels side by side, so it can turn on the spot without scrubbing
and the base moves in any direction (drive type ``four_wheel_steer``, mode
``swerve``). The source URDF keeps its joints, inertias, meshes and wheel
cylinders. The declared lab changes are:

- transmissions, safety controllers and calibration entries of the original
  robot driver are dropped; nothing here reads them;
- the source has no sensor links. A panoramic lab lidar takes the place of the
  base laser, whose 270 deg scan the real base partly covers. The simulators
  leave a robot's own geometry out of its scans, so this one sees all round;
- an ideal IMU sits at the base origin (the real one is in the torso);
- a lab depth camera sits at the source's head plate frame;
- each shoulder lift joint gets 80 N m instead of 30. The source gives the
  motor's effort only, while a spring carries the arm's weight on the real
  robot (up to 49 N m in this model). The extra 50 N m stand for that spring.

The joints above the base use the same lab servos as ``asset_pr2``, the
variant whose base is fixed to the world.
"""
import copy
import math
import xml.etree.ElementTree as ET

from .sensor_config import sensor_parameters

ENTRY = 'urdfs/robots/pr2/pr2.urdf'
# (source prefix, drive prefix, x sign, y sign)
CASTERS = (('fl', 'front_left', 1, 1), ('fr', 'front_right', 1, -1),
           ('bl', 'rear_left', -1, 1), ('br', 'rear_right', -1, -1))
CASTER_XY, CASTER_Z = .2246, .0282      # steering axes in base_link
TWIN_OFFSET = .049                      # each wheel beside its steering axis
WHEEL_RADIUS, WHEEL_WIDTH = .074792, .034
STEER_EFFORT, WHEEL_EFFORT = 6.5, 7.
# Base laser pose of the real robot, from its published description.
LIDAR_XYZ = (.275, 0., .252)
CAMERA_FOV = 1.0472
DRIVER_TAGS = ('safety_controller', 'calibration')
SHOULDERS = ('l_shoulder_lift_joint', 'r_shoulder_lift_joint')
SHOULDER_EFFORT, SPRING_EFFORT = 30., 50.


def _vector(text):
    return [float(value) for value in text.split()]


def check_source(root):
    """Refuse a source whose base differs from the one this adapter was written for."""
    joints = {joint.get('name'): joint for joint in root.findall('joint')}

    def expect(name, parent, xyz, axis, effort):
        joint = joints.get(name)
        if (joint is None or joint.get('type') != 'continuous' or joint.find('parent').get('link') != parent
                or _vector(joint.find('origin').get('xyz')) != xyz
                or any(_vector(joint.find('origin').get('rpy', '0 0 0')))
                or _vector(joint.find('axis').get('xyz')) != axis
                or float(joint.find('limit').get('effort')) != effort):
            raise ValueError('Unexpected PR2 caster joint: '+name)
        return joint.find('child').get('link')

    for source, _, x, y in CASTERS:
        caster = expect(source+'_caster_rotation_joint', 'base_link',
                        [x*CASTER_XY, y*CASTER_XY, CASTER_Z], [0., 0., 1.], STEER_EFFORT)
        for side, sign in (('l', 1), ('r', -1)):
            wheel = expect('%s_caster_%s_wheel_joint' % (source, side), caster,
                           [0., sign*TWIN_OFFSET, 0.], [0., 1., 0.], WHEEL_EFFORT)
            cylinder = root.find("link[@name='%s']/collision/geometry/cylinder" % wheel)
            if cylinder is None or (float(cylinder.get('radius')), float(cylinder.get('length'))) != (WHEEL_RADIUS, WHEEL_WIDTH):
                raise ValueError('Unexpected PR2 wheel contact: '+wheel)
    for name in SHOULDERS:
        if name not in joints or float(joints[name].find('limit').get('effort')) != SHOULDER_EFFORT:
            raise ValueError('Unexpected PR2 shoulder joint: '+name)
    if root.find("link[@name='head_plate_frame']") is None:
        raise ValueError('The PR2 source has no head plate')


def _frame(root, name, parent, xyz, rpy=(0., 0., 0.)):
    ET.SubElement(root, 'link', name=name)
    joint = ET.SubElement(root, 'joint', name=name+'_joint', type='fixed')
    ET.SubElement(joint, 'origin', xyz=' '.join('%.9g' % v for v in xyz), rpy=' '.join('%.9g' % v for v in rpy))
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=name)


def portable_description(root):
    """Apply the declared lab changes in place; returns the sensor configuration."""
    check_source(root)
    for block in root.findall('transmission'):
        root.remove(block)
    for joint in root.findall('joint'):
        for tag in DRIVER_TAGS:
            for item in joint.findall(tag):
                joint.remove(item)
        if joint.get('name') in SHOULDERS:
            joint.find('limit').set('effort', '%g' % (SHOULDER_EFFORT+SPRING_EFFORT))
    _frame(root, 'lab_lidar', 'base_link', LIDAR_XYZ)
    _frame(root, 'base_imu', 'base_link', (0., 0., 0.))
    _frame(root, 'head_camera', 'head_plate_frame', (0., 0., 0.))
    _frame(root, 'head_camera_optical', 'head_camera', (0., 0., 0.), (-math.pi/2, 0., -math.pi/2))
    sensor = ET.SubElement(ET.SubElement(root, 'gazebo', reference='head_camera'), 'sensor',
                           name='rgbd_camera', type='rgbd_camera')
    ET.SubElement(sensor, 'update_rate').text = '5'
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'horizontal_fov').text = str(CAMERA_FOV)
    image = ET.SubElement(camera, 'image')
    for key, value in dict(width='320', height='240', format='R8G8B8').items():
        ET.SubElement(image, key).text = value
    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = '.24'
    ET.SubElement(clip, 'far').text = '8'
    return sensor_parameters(dict(laser_link_name='lab_lidar', scan_samples=640, scan_rate=5., scan_range_min=.15,
        scan_range_max=12., camera_link_name='head_camera', camera_optical_frame='head_camera_optical',
        camera_width=320, camera_height=240, camera_rate=5., camera_horizontal_fov=CAMERA_FOV, camera_near=.24,
        camera_far=8., imu_link_name='base_imu'), ET.tostring(root, encoding='unicode'))


def contracts(root, fixed_articulation):
    """(drive, articulation): the casters' drive and ``asset_pr2``'s servos on the free base."""
    articulation = copy.deepcopy(fixed_articulation)
    if articulation.pop('fixed_base', None) is not True:
        raise ValueError('The PR2 servos are expected from the fixed-base variant')
    # Only a base welded to the world needs these; MuJoCo refuses them on a free one.
    articulation.pop('mujoco_base_contact_exclusions')
    for name in SHOULDERS:
        # The gains of urdf_lab_servos for the raised effort.
        effort = SHOULDER_EFFORT+SPRING_EFFORT
        articulation['joints'][name].update(effort=effort, kp=40.*effort, kd=round(8.*math.sqrt(effort), 6))
    articulation['isaac_native_gravity_compensation'] = True
    mass = sum(float(m.get('value')) for m in root.findall('link/inertial/mass'))
    drive = dict(type='four_wheel_steer', steering_mode='swerve', wheel_radius=WHEEL_RADIUS,
                 wheel_separation=2*CASTER_XY, wheelbase=2*CASTER_XY, twin_wheel_offset=TWIN_OFFSET,
                 max_steer=1.5*math.pi, max_steer_rate=2., max_speed=.3, max_accel=.25, max_angular_speed=.4,
                 max_angular_accel=.4, wheel_force_limit=WHEEL_EFFORT, steer_force_limit=STEER_EFFORT,
                 mujoco_steer_gain=200., mujoco_wheel_velocity_gain=30., mujoco_wheel_armature=.02,
                 mujoco_implicit_wheel_control=True, mujoco_wheel_housing_exclusions=True,
                 mujoco_preserve_fixed_root_inertia=True, mujoco_expected_mass_kg=mass,
                 pybullet_explicit_massless_frames=True, pybullet_expected_mass_kg=mass,
                 pybullet_implicit_cylinders=True)
    for source, corner, _, _ in CASTERS:
        drive[corner+'_steer_joint'] = source+'_caster_rotation_joint'
        drive[corner+'_wheel_joint'] = source+'_caster_l_wheel_joint'
        drive[corner+'_twin_wheel_joint'] = source+'_caster_r_wheel_joint'
    return drive, articulation
