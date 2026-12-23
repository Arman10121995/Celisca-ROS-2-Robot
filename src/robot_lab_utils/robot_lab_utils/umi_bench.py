"""UMI gripper on the lab bench lift, for the URDF backends (R5.8, 2026-12-23).

The source is MuJoCo Menagerie's umi_gripper (MIT, Columbia Artificial Intelligence and Robotics Lab), an MJCF: a base
body on six free positioning joints and two finger holders on slides. The lab reads the MJCF as data and writes the
same three links, two slides, ranges, finger inertias, damping and collision meshes as URDF. The six positioning
joints are left out, since the bench lift or the arm carries the gripper, and so are screws, mirrors, markers and the
rail block (visual only). The source base has no authored inertia: MuJoCo derives one from its two collision meshes,
and the lab declares that value. URDF has no joint spring, so the slides' 100 N/m opening spring is left out.
Both slides are servoed with the same declared effort, as the source's one tendon pulls both fingers equally.
The bench, lift and lab servo rule are shared with the bench hands (hand_bench).
"""
import math
import xml.etree.ElementTree as ET

from robot_lab_utils import hand_bench
from robot_lab_utils.hand_bench import LIFT  # noqa: F401

BASE = 'umi_base'
FINGER_JOINTS = ('left_finger_joint', 'right_finger_joint')
HOLDERS = ('left_finger_holder', 'right_finger_holder')
# MuJoCo 3's compiled base: mass, centre, inertia about it in base axes (mesh volume at 1000 kg/m^3).
BASE_MASS, BASE_COM = 1.56013, (0.0015968, 0.00350428, 0.0228717)
BASE_INERTIA = (0.00406983, 0.00275097, 0.00552622, 0.000181861, 6.78894e-05, -6.90321e-05)   # ixx iyy izz ixy ixz iyz
# Source frame: fingers along the base's +z, opening along x, the handle toward +y and the camera toward -y. Mounted
# fingers down and opening along world y, the camera just ahead of the carriage.
MOUNT_RPY = (math.pi, 0., math.pi/2)
MOUNT_XYZ = (.115, 0., 0.)
# Slide servo effort (the source declares none): 6 to 8 N of squeeze at the grasp target.
FINGER_EFFORT = 20.
EFFORT_UNIT = 'N'
# Lab slide speed limit (the source declares none).
FINGER_VELOCITY = .05
# Declared contact friction of the gripper's links, as the other bench hands.
HAND_FRICTION = 1.
GRIP = FINGER_JOINTS
# The source's joint armature (0.1 kg on each slide).
ISAAC_ARMATURE = dict.fromkeys(FINGER_JOINTS, .1)
HAND = hand_bench.Hand(label='UMI gripper', finger_joints=FINGER_JOINTS, root_link=BASE, grip=GRIP, mount_xyz=MOUNT_XYZ,
                       mount_rpy=MOUNT_RPY, effort=FINGER_EFFORT, friction=HAND_FRICTION)
identifier = HAND.identifier


def _rpy(quaternion):
    """MJCF quat text (w x y z, any length) -> URDF fixed-axis roll pitch yaw."""
    w, x, y, z = (float(v) for v in (quaternion or '1 0 0 0').split())
    n = math.sqrt(w*w+x*x+y*y+z*z)
    w, x, y, z = w/n, x/n, y/n, z/n
    pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
    if abs(abs(pitch)-math.pi/2) < 1e-6:
        return (2*math.atan2(x, w), pitch, 0.)
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)), pitch, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def _origin(parent, node):
    ET.SubElement(parent, 'origin', xyz=node.get('pos', '0 0 0'), rpy='%.9g %.9g %.9g' % _rpy(node.get('quat')))


def _inertial(link, mass, inertia, node=None):
    inertial = ET.SubElement(link, 'inertial')
    if node is None:
        ET.SubElement(inertial, 'origin', xyz='%g %g %g' % BASE_COM, rpy='0 0 0')
    else:
        _origin(inertial, node)
    ET.SubElement(inertial, 'mass', value='%g' % mass)
    ET.SubElement(inertial, 'inertia', **{k: '%g' % v for k, v in zip(('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'), inertia)})


def _meshes(link, body, files):
    """The body's collision meshes, also as its visuals."""
    names = []
    for geom in body.findall('geom'):
        if geom.get('class') != 'collision':
            continue
        for tag in ('visual', 'collision'):
            element = ET.SubElement(link, tag)
            _origin(element, geom)
            ET.SubElement(ET.SubElement(element, 'geometry'), 'mesh', filename=files[geom.get('mesh')])
        names.append(geom.get('mesh'))
    return names


def source_urdf(mjcf_text):
    """umi_gripper.xml text -> plain URDF text, mesh paths relative to the Menagerie umi_gripper directory."""
    source = ET.fromstring(mjcf_text)
    if source.tag != 'mujoco' or source.get('model') != 'umi_gripper' or source.find('compiler').get('meshdir') != 'assets':
        raise ValueError('Expected the Menagerie umi_gripper model')
    files = {mesh.get('file').rsplit('.', 1)[0]: 'assets/'+mesh.get('file') for mesh in source.iterfind('asset/mesh')}
    slide = next(d for d in source.iter('default') if d.get('class') == 'finger_slide').find('joint')
    lower, upper = slide.get('range').split()
    base = source.find('worldbody/body')
    robot = ET.Element('robot', name='umi_gripper')
    link = ET.SubElement(robot, 'link', name=BASE)
    _inertial(link, BASE_MASS, BASE_INERTIA)
    if _meshes(link, base, files) != ['base_link', 'gopro']:
        raise ValueError('Unexpected UMI base meshes')
    bodies = base.findall('body')
    if [body.get('name') for body in bodies] != list(HOLDERS):
        raise ValueError('Unexpected UMI finger bodies')
    for body in bodies:
        joint, inertial = body.find('joint'), body.find('inertial')
        if joint.get('class') != 'finger_slide' or slide.get('type') != 'slide':
            raise ValueError('Unexpected UMI finger joint: '+joint.get('name'))
        link = ET.SubElement(robot, 'link', name=body.get('name'))
        _inertial(link, float(inertial.get('mass')), [*map(float, inertial.get('diaginertia').split()), 0., 0., 0.], inertial)
        _meshes(link, body, files)
        element = ET.SubElement(robot, 'joint', name=joint.get('name'), type='prismatic')
        ET.SubElement(element, 'parent', link=BASE); ET.SubElement(element, 'child', link=body.get('name'))
        _origin(element, body)
        ET.SubElement(element, 'axis', xyz=joint.get('axis'))
        ET.SubElement(element, 'limit', lower=lower, upper=upper, effort='%g' % FINGER_EFFORT, velocity='%g' % FINGER_VELOCITY)
        ET.SubElement(element, 'dynamics', damping=slide.get('damping'), friction='0')
    return ET.tostring(robot, encoding='unicode')


def bench_description(source, mesh_root, name='asset_umi_bench'):
    """Source MJCF text -> bench URDF text with absolute mesh paths (mesh_root: the umi_gripper directory)."""
    return hand_bench.bench_description(HAND, source_urdf(source), mesh_root, name)


def articulation(description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift and the gripper's two slides."""
    return dict(hand_bench.articulation(HAND, description), isaac_joint_armature=dict(ISAAC_ARMATURE))


# Grasp of the umi_bench block (40 mm, 100 g, on a 12 mm post): the flat pads start 41.7 mm either side of the centre
# and meet the block at 21.7 mm of travel. The first stage stops 2.7 mm short of it, the second aims 8 mm past, so both
# servos squeeze alike.
GRASP_STAGES = (dict.fromkeys(FINGER_JOINTS, .019), dict.fromkeys(FINGER_JOINTS, .030))
GRASP_SECONDS = (2., 1.5)
GRASP = dict.fromkeys(FINGER_JOINTS, .030)


def grasp_stages(simulator):
    """The bench grasp's close stages on *simulator*: the same on every backend."""
    return GRASP_STAGES


GRASP_LIFT = 0.
# The umi_bench block centre (worlds/umi_bench.world): 175 mm below the root at the lowest lift, in the middle of the
# 26 mm wide pads, which reach 201 mm below the root.
BENCH_BLOCK = (.118, 0., .145)
# Gripper root under the arm adapter plate (hand_arm), in the level adapter frame: the base's top (27.1 mm behind the
# root) 1 mm below the plate, the pads under the plate's centre.
ARM_MOUNT_XYZ = (0., 0., -.0281)
RELEASE_STAGES = (FINGER_JOINTS,)
RELEASE_SECONDS = (3.,)
RELEASE_HOLD = ((),)
