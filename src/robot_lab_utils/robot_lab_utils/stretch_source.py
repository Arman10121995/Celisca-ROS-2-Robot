"""Official Hello Robot Stretch 3 (stretch_urdf SE3, DexWrist 3, SG3 gripper) for the URDF backends.

The source URDF keeps its kinematics, inertias and meshes. Four declared lab
changes make it a simulated plant, each taken from Hello Robot's own models:

- wheel collisions: the source collision meshes are 0.10 m boxes; they become
  0.0508 m-radius, 25 mm cylinders on the inner side of each wheel frame, as
  in the Hello Robot-provided MuJoCo Menagerie Stretch 3;
- base collision: the source box reaches the floor (z = 0); its bottom is
  raised to 13.7 mm, the Menagerie casterless base;
- caster: the source sphere stays and slides without friction
  (``<gazebo><mu1>0``; Menagerie uses a frictionless contact);
- fingers: the source ships them locked (zero limits, effort and rate); they
  get the Menagerie Stretch 3 range +-0.6 rad and a declared 2 Nm lab servo;
- fingertips: the source collision is a 40 x 40 x 17 mm rounded cup that
  touches an object at a point, so a pinched block pivots; each becomes the
  Menagerie rubber pad, a 40 x 40 x 20 mm box in the same tip frame with
  friction 2 (``<gazebo><mu1>``). Menagerie hangs the pad on two compliant
  hinges so it lies flat on what it holds; the lab pad is rigid, pitched
  18.2 deg about the tip's y axis to lie flat at a 40 mm grasp (within 3 deg
  from 30 to 60 mm). Unpitched, it touched along one edge and the block
  slid out on Isaac.

Isaac's URDF converter refuses unnamed materials: unnamed visual colours get
their link's name, and the head D435i's Collada visual (an unnamed material
inside the mesh) is drawn as its own collision box. Nothing else about the
visuals changes.

Servo gains, efforts below the URDF's 100 Nm placeholders and velocity caps
are lab simulation choices, not Hello Robot hardware tuning.
"""
import math
import xml.etree.ElementTree as ET

from .sensor_config import sensor_parameters

ENTRY = 'stretch_urdf/SE3/stretch_description_SE3_eoa_wrist_dw3_tool_sg3.urdf'
WHEELS = ('joint_left_wheel', 'joint_right_wheel')
# stretch_body base parameters: wheel_diameter_m 0.1016, wheel_separation_m 0.3153.
WHEEL_RADIUS, WHEEL_SEPARATION, WHEEL_WIDTH = .0508, .3153, .025
TELESCOPE = ('joint_arm_l3', 'joint_arm_l2', 'joint_arm_l1', 'joint_arm_l0')
FINGERS = ('joint_gripper_finger_right', 'joint_gripper_finger_left')
FINGER_RANGE = .6
# Positive finger angles open the SG3; the pitched rubber pads meet at
# 0.010 rad and cross below it. Menagerie drives the fingers from -0.2 to
# 0.4 rad (ten times its slide range); the presets keep the open end and close
# to a 4 mm gap. Gap between the fingertip pads, measured in PyBullet with the
# left finger following the right (2026-12-19,
# docs/status/evidence/r59-stretch-grasp-2026-12-19/analysis/gap-pads.json).
GRIP_PRESETS = dict(open=.4, close=.02)
GRIP_APERTURE = ((0, -0.0038), (0.05, 0.0156), (0.1, 0.0352), (0.15, 0.0539), (0.2, 0.0697), (0.25, 0.0854), (0.3, 0.101), (0.35, 0.1165), (0.4, 0.1318))
BASE_MOTION_LIMITS = (.025, .1)
BASE_BOTTOM_M = .0137
FINGERTIPS = ('link_gripper_fingertip_right', 'link_gripper_fingertip_left')
# Menagerie Stretch 3 "rubber" class: box 0.02 0.02 0.01 half-size at z 0.01, friction 2.
FINGERTIP_PAD, FINGERTIP_FRICTION = (.04, .04, .02), 2.
# Pad face parallel to the closing line at the 40 mm grasp (finger 0.138 rad;
# docs/status/evidence/r59-stretch-grasp-2026-12-19/analysis/pad_align.py).
FINGERTIP_PAD_PITCH = .3169
# Declared lab servos: (effort N or Nm, kp, kd, max velocity).
SERVOS = {
    'joint_lift': (100., 15000., 1800., .1),
    'joint_arm_l3': (100., 4000., 400., .05),
    'joint_wrist_yaw': (10., 400., 25., .5),
    'joint_wrist_pitch': (10., 400., 25., .5),
    'joint_wrist_roll': (10., 200., 12., .5),
    # kp sets the squeeze of a width-targeted close: 4 mm (0.012 rad) gives 1.8 Nm,
    # inside the 2 Nm cap, so both fingers stay linear and hold the block centred.
    'joint_gripper_finger_right': (2., 150., 9., .6),
    'joint_head_pan': (5., 200., 18., .5),
    'joint_head_tilt': (5., 200., 18., .5),
}
# Hello Robot's stow posture (the Menagerie Stretch 3 "stow" keyframe; stretch_body stow).
HOME = dict(joint_lift=.23, joint_arm_l3=0., joint_wrist_yaw=3.14, joint_wrist_pitch=-.4, joint_wrist_roll=0.,
            joint_gripper_finger_right=0., joint_head_pan=0., joint_head_tilt=0.)


def _vector(text):
    return [float(value) for value in text.split()]


def check_source(root):
    """Refuse a source whose interface differs from the one this adapter was written for."""
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    for name, side in zip(WHEELS, (1, -1)):
        joint = joints.get(name)
        if (joint is None or joint.get('type') != 'continuous' or joint.find('parent').get('link') != 'base_link'
                or not all(math.isclose(a, b, abs_tol=1e-6) for a, b in zip(_vector(joint.find('origin').get('xyz')), (0., side*.17035, WHEEL_RADIUS)))
                or not math.isclose(_vector(joint.find('origin').get('rpy'))[0], -math.pi/2, abs_tol=1e-4)
                or joint.find('axis').get('xyz') != '0 0 1'):
            raise ValueError('Unexpected Stretch wheel joint: '+name)
    for name in (*SERVOS, *TELESCOPE, *FINGERS):
        if name not in joints or joints[name].get('type') not in ('prismatic', 'revolute'):
            raise ValueError('Missing Stretch source joint: '+name)
    for name in FINGERS:
        limit = joints[name].find('limit')
        if any(float(limit.get(key)) != 0. for key in ('lower', 'upper', 'effort', 'velocity')):
            raise ValueError('Stretch finger limits changed upstream; review the declared finger range: '+name)
    for name in TELESCOPE:
        limit = joints[name].find('limit')
        if (float(limit.get('lower')), float(limit.get('upper'))) != (0., .13):
            raise ValueError('Unexpected Stretch telescope range: '+name)
    caster = root.find("link[@name='caster_link']/collision/geometry/sphere")
    if caster is None or float(caster.get('radius')) != .032:
        raise ValueError('Unexpected Stretch caster')
    for name in ('laser', 'base_imu', 'camera_color_frame', 'camera_color_optical_frame',
                 'gripper_camera_color_frame', 'gripper_camera_color_optical_frame'):
        if root.find("link[@name='%s']" % name) is None:
            raise ValueError('Missing Stretch sensor frame: '+name)


# Gripper D405 colour optics (Intel: 87 deg horizontal, 7 cm minimum depth) at its 424x240 mode and the lab's 5 Hz,
# as the URDF bridges' wrist camera: it sees the top of a block held in the jaws.
GRIPPER_CAMERA = dict(wrist_camera_link_name='gripper_camera_color_frame',
                      wrist_camera_optical_frame='gripper_camera_color_optical_frame', wrist_camera_width=424,
                      wrist_camera_height=240, wrist_camera_rate=5., wrist_camera_horizontal_fov=1.5184,
                      wrist_camera_near=.07, wrist_camera_far=2.)


def portable_description(root):
    """Apply the declared lab changes in place; returns the sensor configuration."""
    check_source(root)
    for name, side in zip(('link_left_wheel', 'link_right_wheel'), (-1, 1)):
        link = root.find("link[@name='%s']" % name)
        for collision in link.findall('collision'):
            link.remove(collision)
        collision = ET.SubElement(link, 'collision')
        # Wheel frame z is the axle (world +y on both sides); the tread sits inward of the frame.
        ET.SubElement(collision, 'origin', xyz='0 0 %.4f' % (side*WHEEL_WIDTH/2), rpy='0 0 0')
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'cylinder', radius=str(WHEEL_RADIUS), length=str(WHEEL_WIDTH))
    base = root.find("link[@name='base_link']")
    for collision in base.findall('collision'):
        base.remove(collision)
    # The source collision is the box (-0.2865, -0.1805, 0) - (0.0585, 0.1815, 0.171).
    low, high = (-.2865, -.1805, BASE_BOTTOM_M), (.0585, .1815, .171)
    collision = ET.SubElement(base, 'collision')
    ET.SubElement(collision, 'origin', xyz=' '.join('%.5f' % ((a+b)/2) for a, b in zip(low, high)), rpy='0 0 0')
    ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=' '.join('%.5f' % (b-a) for a, b in zip(low, high)))
    # The head D435i visual is a Collada mesh whose material has no name, which
    # Isaac's URDF converter refuses; draw it as its own collision box instead.
    (camera,) = root.findall("link[@name='camera_link']/visual")
    mesh = camera.find('geometry/mesh')
    box = root.find("link[@name='camera_link']/collision")
    if mesh is None or not mesh.get('filename', '').endswith('d435.dae') or box is None:
        raise ValueError('Unexpected Stretch head camera visual')
    camera.remove(camera.find('geometry'))
    camera.remove(camera.find('origin'))
    camera.insert(0, ET.fromstring(ET.tostring(box.find('geometry'))))
    camera.insert(0, ET.fromstring(ET.tostring(box.find('origin'))))
    ET.SubElement(ET.SubElement(camera, 'material', name='camera_link_colour'), 'color', rgba='0.25 0.25 0.25 1')
    # The SolidWorks export names every visual colour ""; Isaac's URDF converter needs material names.
    for link in root.findall('link'):
        for index, material in enumerate(link.findall('visual/material')):
            if not material.get('name'):
                material.set('name', '%s_colour%s' % (link.get('name'), index or ''))
    for name in FINGERTIPS:
        link = root.find("link[@name='%s']" % name)
        (collision,) = link.findall('collision')
        if not collision.find('geometry/mesh').get('filename', '').endswith('_collision.STL'):
            raise ValueError('Unexpected Stretch fingertip collision: '+name)
        link.remove(collision)
        collision = ET.SubElement(link, 'collision')
        half = FINGERTIP_PAD[2]/2
        ET.SubElement(collision, 'origin', rpy='0 %g 0' % FINGERTIP_PAD_PITCH, xyz='%.5f 0 %.5f' % (
            half*math.sin(FINGERTIP_PAD_PITCH), half*math.cos(FINGERTIP_PAD_PITCH)))
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=' '.join('%g' % v for v in FINGERTIP_PAD))
        pad = ET.SubElement(root, 'gazebo', reference=name)
        for key in ('mu1', 'mu2'):
            ET.SubElement(pad, key).text = '%g' % FINGERTIP_FRICTION
    friction = ET.SubElement(root, 'gazebo', reference='caster_link')
    ET.SubElement(friction, 'mu1').text = '0'
    ET.SubElement(friction, 'mu2').text = '0'
    for name in FINGERS:
        limit = root.find("joint[@name='%s']/limit" % name)
        effort, _, _, rate = SERVOS[FINGERS[0]]
        limit.attrib.update(lower=str(-FINGER_RANGE), upper=str(FINGER_RANGE), effort=str(effort), velocity=str(rate))
    # Head D435i colour optics at a reduced lab rate; panoramic lab lidar at the source RPLidar frame.
    camera_frame = 'camera_color_frame'
    sensor = ET.SubElement(ET.SubElement(root, 'gazebo', reference=camera_frame), 'sensor', name='rgbd_camera', type='rgbd_camera')
    ET.SubElement(sensor, 'update_rate').text = '5'
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'horizontal_fov').text = '1.2043'
    image = ET.SubElement(camera, 'image')
    for key, value in dict(width='320', height='240', format='R8G8B8').items():
        ET.SubElement(image, key).text = value
    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = '.28'
    ET.SubElement(clip, 'far').text = '8'
    return sensor_parameters(dict(laser_link_name='laser', scan_samples=640, scan_rate=5., scan_range_min=.15,
        scan_range_max=12., camera_link_name=camera_frame, camera_optical_frame='camera_color_optical_frame',
        camera_width=320, camera_height=240, camera_rate=5., camera_horizontal_fov=1.2043, camera_near=.28,
        camera_far=8., imu_link_name='base_imu', **GRIPPER_CAMERA), ET.tostring(root, encoding='unicode'))


def contracts(root):
    """(drive, articulation) for a portable description."""
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    articulation = dict(schema='robot_lab.urdf_articulation.v1', panel='arm', home=dict(HOME), joints={},
                        couplings={name: dict(joint=TELESCOPE[0], multiplier=1.) for name in TELESCOPE[1:]},
                        grip_joints=[FINGERS[0]], spawn_at_home=True)
    # One SG3 motor drives both fingers through a linkage: the coupling is
    # mechanical (PyBullet gears them; two free servos chattered and slid the
    # block 2 cm). The left keeps a follower servo: a passive PhysX mimic on a
    # 6e-5 kg m^2 finger yielded 0.25 rad to the squeeze (2026-12-19).
    articulation['couplings'][FINGERS[1]] = dict(joint=FINGERS[0], multiplier=1., offset=0., mechanical=True,
                                                 tolerance=.03)
    # Isaac adds a PhysX mimic beside that servo, as PyBullet's gear: two equal
    # servos alone pinned the block off-centre and one run dropped it.
    articulation['isaac_mechanical_mimic'] = True
    articulation['grip_presets'] = {FINGERS[0]: dict(GRIP_PRESETS)}
    articulation['grip_aperture'] = {FINGERS[0]: [list(pair) for pair in GRIP_APERTURE]}
    # The arm's own swing rocks the standing base up to 0.053 rad/s (PyBullet,
    # 2026-12-19), past the default 0.05 rad/s hold; the lab limit stays a
    # fifth of the 0.5 rad/s drive cap.
    articulation['base_motion_limits'] = list(BASE_MOTION_LIMITS)
    # A held grip keeps this squeeze while the base drives (the hold): the
    # 4 mm close, 0.012 rad (1.8 Nm). At the 0.005 default (0.75 Nm) the fetch
    # block slid 3 cm down the pads during the Isaac carry (2026-12-19).
    articulation['grip_hold_squeeze'] = .012
    for name, (effort, kp, kd, rate) in SERVOS.items():
        limit = joints[name].find('limit')
        low, high = float(limit.get('lower')), float(limit.get('upper'))
        if not low <= HOME[name] <= high:
            raise ValueError('Stretch home outside the source range: '+name)
        articulation['joints'][name] = dict(mode='position', lower=low, upper=high, effort=effort,
                                            max_velocity=min(rate, float(limit.get('velocity'))), kp=kp, kd=kd)
    mass = sum(float(m.get('value')) for m in root.findall('link/inertial/mass'))
    drive = dict(type='diff', left_wheel_joint=WHEELS[0], right_wheel_joint=WHEELS[1], wheel_radius=WHEEL_RADIUS,
                 wheel_separation=WHEEL_SEPARATION, max_speed=.2, max_accel=.2, max_angular_speed=.5,
                 max_angular_accel=.5, wheel_force_limit=6., pybullet_explicit_massless_frames=True,
                 pybullet_expected_mass_kg=mass+1e-6, pybullet_implicit_cylinders=True, isaac_source_friction=True)
    return drive, articulation
