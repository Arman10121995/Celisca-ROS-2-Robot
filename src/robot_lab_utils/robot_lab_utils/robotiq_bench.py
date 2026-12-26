"""Robotiq 2F-85 gripper on the lab bench lift, for the URDF backends (R5.8, 2026-12-23).

The source is Robotiq's own robotiq_description (BSD-3-Clause), one xacro macro whose links and joints are plain URDF
with ${prefix} and ${parent} in their names. The lab reads the macro as data, without running xacro: its links, joints,
limits, inertias and meshes are kept; the ros2_control block, the base joint to the caller's parent and the fingertips'
Gazebo <surface> blocks (friction 100000) are left out. One motor drives the gripper: every other joint is a source
<mimic> of the left knuckle, half of them with multiplier -1. The articulation contract takes positive multipliers
only, so those joints get the opposite axis, the mirrored range and multiplier 1, which is the same motion.
The bench, lift and lab servo rule are shared with the bench hands (hand_bench).
"""
import math
import xml.etree.ElementTree as ET

from robot_lab_utils import hand_bench
from robot_lab_utils.hand_bench import LIFT  # noqa: F401

PREFIX = 'robotiq_85_'
KNUCKLE = PREFIX+'left_knuckle_joint'
FINGER_JOINTS = (KNUCKLE,)
FOLLOWERS = tuple(PREFIX+name+'_joint' for name in (
    'right_knuckle', 'left_inner_knuckle', 'right_inner_knuckle', 'left_finger_tip', 'right_finger_tip'))
PACKAGE = 'package://robotiq_description/'
XACRO = '{http://wiki.ros.org/xacro}'
# Source frame: fingers along the root's +z, opening along x. Mounted fingers down and opening along world y, the body
# (0.0375 half depth) just ahead of the carriage.
MOUNT_RPY = (math.pi, 0., math.pi/2)
MOUNT_XYZ = (.032, 0., 0.)
# Knuckle servo effort: about 35 N at a pad on the 57 mm finger, inside the 2F-85's published 20-235 N grip force (the
# source declares 50 Nm, about 880 N at the pad).
FINGER_EFFORT = 2.
# Declared contact friction of the gripper's links, as the other bench hands.
HAND_FRICTION = 1.
GRIP = (KNUCKLE,)
# The source linkage is rigid. PyBullet's default gears (.1) let a loaded fingertip drift past its 0.8 rad limit while the
# knuckle stood at 0.54, and the articulation interface latched a bounds fault.
GEAR_ERP = .9
# Rotor inertia added on Isaac: MuJoCo Menagerie's 2F-85 armature (drivers 0.005 kg m^2, the other linkage joints 0.001).
# PhysX scales a mimic's stiffness with the joints' inertia: on the bare 1e-5 kg m^2 links the closed linkage gave way by
# up to 0.24 rad and pushed the block 3 to 6 mm sideways, and one of three releases ended 6.8 mm off (2026-12-23).
ISAAC_ARMATURE = {name: .005 if name.endswith(('left_knuckle_joint', 'right_knuckle_joint')) else .001
                  for name in (KNUCKLE, *FOLLOWERS)}
HAND = hand_bench.Hand(label='Robotiq 2F-85', finger_joints=FINGER_JOINTS, root_link=PREFIX+'base_link', grip=GRIP,
                       mount_xyz=MOUNT_XYZ, mount_rpy=MOUNT_RPY, effort=FINGER_EFFORT, friction=HAND_FRICTION,
                       couplings=tuple((name, KNUCKLE) for name in FOLLOWERS), gear_erp=GEAR_ERP)
identifier = HAND.identifier


def source_urdf(macro_text):
    """robotiq_2f_85_macro.urdf.xacro text -> plain URDF text, mesh paths relative to robotiq_description."""
    macro = ET.fromstring(macro_text).find(XACRO+'macro')
    if macro is None or macro.get('name') != 'robotiq_gripper':
        raise ValueError('Expected the robotiq_gripper macro')
    robot = ET.Element('robot', name='robotiq_2f_85')
    for element in macro:
        if element.tag not in ('link', 'joint'):
            continue
        if element.tag == 'joint' and element.find('parent').get('link') == '${parent}':
            continue
        for node in element.iter():
            for key, value in node.attrib.items():
                node.set(key, value.replace('${prefix}', ''))
        for collision in element.findall('collision'):
            for surface in collision.findall('surface'):
                collision.remove(surface)
        for mesh in element.iter('mesh'):
            if not mesh.get('filename').startswith(PACKAGE):
                raise ValueError('Unexpected Robotiq mesh path: '+mesh.get('filename'))
            mesh.set('filename', mesh.get('filename')[len(PACKAGE):])
        if element.tag == 'joint' and element.find('mimic') is not None:
            unit_mimic(element, KNUCKLE)
        robot.append(element)
    text = ET.tostring(robot, encoding='unicode')
    if '${' in text or XACRO in text:
        raise ValueError('The Robotiq macro uses xacro the lab reader does not know')
    return text


def unit_mimic(joint, driver):
    """Write a multiplier -1 mimic of *driver* as the same motion about the opposite axis with multiplier 1."""
    mimic, axis, limit = joint.find('mimic'), joint.find('axis'), joint.find('limit')
    multiplier = float(mimic.get('multiplier', 1))
    if mimic.get('joint') != driver or abs(multiplier) != 1. or float(mimic.get('offset', 0)):
        raise ValueError('Unexpected Robotiq mimic: '+joint.get('name'))
    if multiplier < 0:
        axis.set('xyz', ' '.join('%g' % (-float(v) or 0.) for v in axis.get('xyz').split()))
        lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        limit.set('lower', '%g' % (-upper or 0.)); limit.set('upper', '%g' % (-lower or 0.))
    mimic.set('multiplier', '1')


def bench_description(source, mesh_root, name='asset_robotiq_bench'):
    """Source macro text -> bench URDF text with absolute mesh paths (mesh_root: the robotiq_description directory)."""
    return hand_bench.bench_description(HAND, source_urdf(source), mesh_root, name)


def articulation(description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift and the gripper's one motor."""
    return dict(hand_bench.articulation(HAND, description), isaac_joint_armature=dict(ISAAC_ARMATURE))


# Grasp of the robotiq_bench block (40 mm, 100 g, on a 12 mm post): the pads stay parallel and meet the block at a
# knuckle angle of about 0.45, 123 to 161 mm below the root, over the block's middle; the target lies past it, so the
# servo squeezes at its declared effort. Its two stages first bring the pads near the block, then close on it.
GRASP_STAGES = ({KNUCKLE: .4}, {KNUCKLE: .55})
GRASP_SECONDS = (2.5, 2.)
GRASP = {KNUCKLE: .55}


def grasp_stages(simulator):
    """The bench grasp's close stages on *simulator*: the same on every backend."""
    return GRASP_STAGES


GRASP_LIFT = 0.
# The robotiq_bench block centre (worlds/robotiq_bench.world): 145 mm below the root at the lowest lift.
BENCH_BLOCK = (.032, 0., .175)
# Gripper root under the arm adapter plate (hand_arm), in the level adapter frame: the body (its base mesh reaches
# 3.4 mm behind the root) centred on the plate, 1 mm below it.
ARM_MOUNT_XYZ = (0., 0., -.0044)
RELEASE_STAGES = ((KNUCKLE,),)
RELEASE_SECONDS = (3.,)
RELEASE_HOLD = ((),)
