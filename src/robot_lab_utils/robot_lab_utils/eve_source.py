"""Halodi EVE R3 (halodi-robot-models, Apache-2.0) as a driven wheeled humanoid.

EVE R3 stands on two driven wheels and a rear ball, so it is statically
stable and needs no balance controller. The source URDF keeps its joints,
inertias, visual meshes, wheel cylinders and frictionless rear sphere. The
declared lab changes are:

- root: the source tree starts at ``pelvis`` and hangs the wheels below the
  leg. The simulators read odometry from the root link and carry gravity for
  the links outward of a joint, so the tree is re-rooted at the drive base.
  A reversed joint keeps its angle, range and pose: its axis changes sign
  and its old parent's frame moves to the joint. ``base_footprint`` is a
  massless root on the floor midway between the wheels;
- hands: the source hands need the vendors' separate mesh packages, so the
  arms end at the palms;
- limits: the source gives every joint effort and velocity as -1
  (undeclared). They become the lab servo limits below, which are not Halodi
  motor data;
- leg: one lift channel. The hip and ankle pitch follow the knee at minus
  half its angle, which raises and lowers the torso upright and keeps the
  centre of mass at least 4.9 cm behind the axle for every arm posture and
  hip yaw (sampled on the source kinematics). A free hip or ankle tips the
  robot over: with both arms forward, a 0.9 rad hip pitch puts it 2.8 cm
  ahead of the axle, where nothing supports it. The two roll joints hold
  zero; the hip yaw stays free;
- collisions: the source has the wheels and the ball only. The base and the
  torso each get a box from their visual mesh; the leg, arms and head have
  no contacts;
- sensors: a declared lab lidar above the base front, the source base IMU
  pose, and the source head depth camera at a reduced rate and resolution.
"""
import math
import xml.etree.ElementTree as ET

from .sensor_config import sensor_parameters

ENTRY = 'eve_r3_description/urdf/eve_r3.urdf'
WHEELS = ('j_l_wheel_y', 'j_r_wheel_y')
WHEEL_RADIUS, WHEEL_SEPARATION, WHEEL_WIDTH = .1524, .53966, .03
AXLE_X, AXLE_Z = .142, .019        # wheel axle in the source base frame
BALL = (-.284, 0., .019)           # rear sphere, as large as the wheels
LEG = ('j_ankle_x', 'j_ankle_y', 'j_knee_y', 'j_hip_y', 'j_hip_x', 'j_hip_z')
LIFT = 'j_knee_y'
LIFT_RATIO = -.5                   # hip and ankle pitch per knee angle: torso upright
LIFT_FOLLOWERS = ('j_hip_y', 'j_ankle_y')
LEG_ROLLS = ('j_hip_x', 'j_ankle_x')
ROLL_HOLD = .01                    # rad; a held roll keeps its servo within this range
ARM = ('shoulder_y', 'shoulder_x', 'shoulder_z', 'elbow_y', 'elbow_z', 'wrist_y', 'wrist_x')
# Boxes in the link frames, from the visual mesh bounds: (low, high).
# The base box stays 6 cm above the floor and between the wheels.
BASE_BOX = ((-.30, -.22, -.07), (.25, .22, .066))
TORSO_BOX = ((-.119, -.15, .204), (.129, .15, .74))
# Lidar mast above the wheel tops (0.305 m), ahead of the leg.
LIDAR_XYZ = (.2, 0., .2)
CAMERA_FOV = 1.5708

# Lab servos: (effort Nm, kp, kd, max velocity rad/s). The leg carries 58 kg:
# knee 64 Nm at a 0.4 rad crouch, so its limit is 200 Nm. Leg damping is near
# critical for that load; the arm gains follow the lab servo rule.
def _arm(effort, rate):
    return effort, 40.*effort, 8.*math.sqrt(effort), rate


SERVOS = {name: (200., 10000., 900., .25) for name in LEG}
for _side in 'lr':
    for _joint, _effort in zip(ARM, (60., 60., 40., 40., 15., 10., 10.)):
        SERVOS['j_%s_%s' % (_side, _joint)] = _arm(_effort, .35)
SERVOS['j_neck_y'] = _arm(10., .35)
# A slight crouch: the knee leaves its zero stop and the load stays over the ankle.
HOME = dict.fromkeys(SERVOS, 0.)
HOME.update(j_hip_y=-.3, j_knee_y=.6, j_ankle_y=-.3, j_l_elbow_y=-.4, j_r_elbow_y=-.4)


def _vector(text):
    return [float(value) for value in text.split()]


def _origin(element):
    """The element's origin; the source always writes one."""
    origin = element.find('origin')
    if origin is None:
        raise ValueError('EVE source element without an origin')
    return origin


def check_source(root):
    """Refuse a source whose interface differs from the one this adapter was written for."""
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    for name, side in zip(WHEELS, (1, -1)):
        joint = joints.get(name)
        if (joint is None or joint.get('type') != 'continuous' or joint.find('parent').get('link') != 'base'
                or _vector(_origin(joint).get('xyz')) != [AXLE_X, side*WHEEL_SEPARATION/2, AXLE_Z]
                or _vector(_origin(joint).get('rpy')) != [0., 0., 0.]
                or _vector(joint.find('axis').get('xyz')) != [0., 1., 0.]):
            raise ValueError('Unexpected EVE wheel joint: '+name)
        cylinder = root.find("link[@name='%s']/collision/geometry/cylinder" % joint.find('child').get('link'))
        if cylinder is None or (float(cylinder.get('radius')), float(cylinder.get('length'))) != (WHEEL_RADIUS, WHEEL_WIDTH):
            raise ValueError('Unexpected EVE wheel contact: '+name)
    ball = root.find("link[@name='base']/collision")
    if (ball is None or ball.find('geometry/sphere') is None
            or float(ball.find('geometry/sphere').get('radius')) != WHEEL_RADIUS
            or tuple(_vector(_origin(ball).get('xyz'))) != BALL):
        raise ValueError('Unexpected EVE rear ball')
    friction = [block for block in root.findall("gazebo[@reference='base']") if block.find('mu1') is not None]
    if len(friction) != 1 or float(friction[0].findtext('mu1')) != 0. or float(friction[0].findtext('mu2')) != 0.:
        raise ValueError('The EVE rear ball must slide without friction')
    for name in SERVOS:
        if name not in joints or joints[name].get('type') != 'revolute':
            raise ValueError('Missing EVE source joint: '+name)
        limit = joints[name].find('limit')
        if (float(limit.get('effort')), float(limit.get('velocity'))) != (-1., -1.):
            raise ValueError('EVE limits are declared upstream now; review the lab servos: '+name)


def reroot(root, link):
    """Make ``link`` the tree's root by reversing the joints above it, in place.

    Only joints without rotation in their origins (the whole EVE leg) are
    handled: the reversed parent's contents then just shift by the offset.
    """
    parents = {joint.find('child').get('link'): joint for joint in root.findall('joint')}
    chain = []
    while link in parents:
        chain.append(parents[link])
        link = parents[link].find('parent').get('link')
    offset = [0., 0., 0.]      # the reversed parent's old origin, seen from its new frame
    for joint in chain:
        origin, parent, child = _origin(joint), joint.find('parent'), joint.find('child')
        if any(_vector(origin.get('rpy', '0 0 0'))):
            raise ValueError('Cannot reverse a rotated joint origin: '+joint.get('name'))
        xyz = _vector(origin.get('xyz'))
        old, new = parent.get('link'), child.get('link')
        # The joint sits where the child frame was; that frame may itself have moved.
        origin.set('xyz', ' '.join('%.9g' % value for value in offset))
        parent.set('link', new)
        child.set('link', old)
        axis = joint.find('axis')
        axis.set('xyz', ' '.join('%g' % (-value or 0.) for value in _vector(axis.get('xyz'))))
        offset = [-value for value in xyz]
        moved = [_origin(item) for item in root.find("link[@name='%s']" % old)
                 if item.tag in ('inertial', 'visual', 'collision')]
        moved += [_origin(other) for other in root.findall('joint')
                  if other not in chain and other.find('parent').get('link') == old]
        for item in moved:
            item.set('xyz', ' '.join('%.9g' % (a+b) for a, b in zip(_vector(item.get('xyz')), offset)))
    return [joint.get('name') for joint in chain]


def _drop_subtree(root, link):
    """Remove a link, the joint that carries it and everything beyond it."""
    pending, removed = [link], set()
    while pending:
        name = pending.pop()
        removed.add(name)
        pending += [joint.find('child').get('link') for joint in root.findall('joint')
                    if joint.find('parent').get('link') == name]
    for item in list(root):
        if ((item.tag == 'link' and item.get('name') in removed)
                or (item.tag == 'joint' and item.find('child').get('link') in removed)
                or (item.tag == 'gazebo' and item.get('reference') in removed)):
            root.remove(item)
    return removed


def _frame(root, name, parent, xyz, rpy=(0., 0., 0.)):
    ET.SubElement(root, 'link', name=name)
    joint = ET.SubElement(root, 'joint', name=name+'_joint', type='fixed')
    ET.SubElement(joint, 'origin', xyz=' '.join('%.9g' % v for v in xyz), rpy=' '.join('%.9g' % v for v in rpy))
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=name)


def _box(link, box):
    low, high = box
    collision = ET.SubElement(link, 'collision')
    ET.SubElement(collision, 'origin', xyz=' '.join('%.6g' % ((a+b)/2) for a, b in zip(low, high)), rpy='0 0 0')
    ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=' '.join('%.6g' % (b-a) for a, b in zip(low, high)))


def portable_description(root):
    """Apply the declared lab changes in place; returns the sensor configuration."""
    check_source(root)
    for side in 'lr':
        palm = side+'_palm'
        for joint in root.findall('joint'):
            if joint.find('parent').get('link') == palm:
                _drop_subtree(root, joint.find('child').get('link'))
    if set(reroot(root, 'base')) != set(LEG):
        raise ValueError('Unexpected EVE leg chain')
    for joint in root.findall('joint'):
        if joint.get('name') in SERVOS:
            effort, _, _, rate = SERVOS[joint.get('name')]
            joint.find('limit').attrib.update(effort='%g' % effort, velocity='%g' % rate)
        elif joint.get('name') in WHEELS:
            # The source writes +-1e16 for "no range"; a continuous joint has none.
            limit = joint.find('limit')
            limit.attrib.clear()
            limit.attrib.update(effort='15', velocity='10')
    # Source sensors and their Gazebo Classic plugins; the poses are kept below.
    for block in root.findall('gazebo'):
        if block.find('sensor') is not None:
            root.remove(block)
    base, torso = (root.find("link[@name='%s']" % name) for name in ('base', 'pelvis'))
    _box(base, BASE_BOX)
    _box(torso, TORSO_BOX)
    _frame(root, 'base_footprint', 'base', (0., 0., 0.))
    # The new root carries the base, not the other way round.
    root_joint = root.find("joint[@name='base_footprint_joint']")
    root_joint.set('name', 'base_joint')
    root_joint.find('parent').set('link', 'base_footprint')
    root_joint.find('child').set('link', 'base')
    root_joint.find('origin').set('xyz', '%.9g 0 %.9g' % (-AXLE_X, WHEEL_RADIUS-AXLE_Z))
    _frame(root, 'lab_lidar', 'base', LIDAR_XYZ)
    _frame(root, 'base_imu', 'base', (.23412, .1925, .013))
    _frame(root, 'head_camera', 'head', (.116669, 0., .17015), (0., .174533, 0.))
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


def contracts(root):
    """(drive, articulation) for a portable description."""
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    articulation = dict(schema='robot_lab.urdf_articulation.v1', panel='arm', home=dict(HOME), joints={},
                        couplings={}, spawn_at_home=True, isaac_native_gravity_compensation=True)
    for name in LIFT_FOLLOWERS:
        articulation['couplings'][name] = dict(joint=LIFT, multiplier=LIFT_RATIO, offset=0., tolerance=.03)
    for name, (effort, kp, kd, rate) in SERVOS.items():
        if name in LIFT_FOLLOWERS:
            continue
        limit = joints[name].find('limit')
        low, high = float(limit.get('lower')), float(limit.get('upper'))
        if name in LEG_ROLLS:
            low, high = max(low, -ROLL_HOLD), min(high, ROLL_HOLD)
        if not low <= HOME[name] <= high:
            raise ValueError('EVE home outside the source range: '+name)
        articulation['joints'][name] = dict(mode='position', lower=low, upper=high, effort=effort,
                                            max_velocity=rate, kp=kp, kd=kd)
    mass = sum(float(m.get('value')) for m in root.findall('link/inertial/mass'))
    drive = dict(type='diff', left_wheel_joint=WHEELS[0], right_wheel_joint=WHEELS[1], wheel_radius=WHEEL_RADIUS,
                 wheel_separation=WHEEL_SEPARATION, max_speed=.2, max_accel=.2, max_angular_speed=.4,
                 max_angular_accel=.4, wheel_force_limit=15., mujoco_wheel_velocity_gain=30.,
                 mujoco_wheel_armature=.02, mujoco_implicit_wheel_control=True,
                 mujoco_preserve_fixed_root_inertia=True, mujoco_expected_mass_kg=mass,
                 pybullet_explicit_massless_frames=True, pybullet_expected_mass_kg=mass+1e-6,
                 pybullet_implicit_cylinders=True, isaac_source_friction=True)
    return drive, articulation
