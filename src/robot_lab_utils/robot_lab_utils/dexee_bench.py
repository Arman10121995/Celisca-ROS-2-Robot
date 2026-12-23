"""Shadow DEX-EE hand on the lab bench lift, for the URDF backends (R5.8, 2026-12-23).

The source is MuJoCo Menagerie's shadow_dexee (Apache-2.0, Shadow Robot Company), an MJCF: a base body and three
identical four-joint fingers, each its own root welded in place. The lab reads the MJCF as data and writes the same
links, joints, ranges, damping, friction loss, visual and collision meshes as URDF, the finger roots fixed to the hand
base. The source gives each body a mass and lets MuJoCo derive its inertia from the visual mesh; the lab declares those
derived values. Two things have no URDF form and are left out: the authored PID servos (the lab servo rule replaces
them) and the source's gravity compensation, so here the servos carry the finger weight.
The bench, lift and lab servo rule are shared with the other bench hands (hand_bench).
"""
import math
import xml.etree.ElementTree as ET

from robot_lab_utils import hand_bench
from robot_lab_utils.hand_bench import LIFT  # noqa: F401

BASE = 'hand_base'
FINGERS = ('F0', 'F1', 'F2')   # the thumb, then its two opposing fingers
FINGER_JOINTS = tuple('%s_J%d' % (finger, n) for finger in FINGERS for n in range(4))
# MuJoCo 3's compiled bodies: mass, centre, inertia about it in body axes (ixx iyy izz ixy ixz iyz).
INERTIALS = dict(
    hand_base=(.51, (.00120124, .00673, .0840169),
               (.00143111, .00178136, .00080715, 6.48572e-07, 3.61226e-05, -6.58142e-05)),
    finger_base=(.89937782, (0., .010546, .0704802), (.00149104, .0015545, .000452822, 0., 0., .000119845)),
    finger_knuckle=(.13077995, (-.000233771, -.00783767, -.0152951),
                    (6.23243e-05, 4.07378e-05, 5.07542e-05, -5.24433e-07, 1.09215e-07, 9.3146e-06)),
    finger_proximal=(.09614332, (-.000964459, -.0162177, .00262246),
                     (3.94809e-05, 1.66386e-05, 4.43057e-05, 5.61568e-07, 5.94739e-08, 1.07503e-06)),
    finger_middle=(.05585897, (-5.31244e-05, -.0148875, .00241597),
                   (1.58618e-05, 7.92446e-06, 1.84039e-05, -1.29726e-07, -1.72036e-08, 2.78783e-07)),
    finger_distal=(.02766365, (-.00122105, -.00350507, .00726902),
                   (4.18489e-06, 3.6679e-06, 1.68962e-06, 1.02357e-07, -2.10739e-07, 9.87999e-07)))
# Source frame: fingers along the base's +z, the thumb on +y. Mounted fingers down with the thumb toward world -y.
MOUNT_RPY = (math.pi, 0., 0.)
MOUNT_XYZ = (.115, 0., .14)
# The source's actuator force ranges are lopsided; each joint declares the smaller side.
JOINT_EFFORT = (.53, .35, .52, .3)
FINGER_EFFORT = max(JOINT_EFFORT)
# The source actuators' slew limit.
FINGER_VELOCITY = 3.14159
# Declared contact friction of the hand's links (the source's fingertip and link friction).
HAND_FRICTION = 1.
GRIP = tuple('%s_J%d' % (finger, n) for finger in FINGERS for n in (1, 2, 3))
# The source's joint armature.
ISAAC_ARMATURE = dict.fromkeys(FINGER_JOINTS, 8e-5)
# At zero a fingertip sits inside the object, so the hand opens to, and starts at, the synthesized grasp's opening.
HOME = {'F0_J0': -.001, 'F0_J1': -1.039, 'F0_J2': .633, 'F0_J3': -.118, 'F1_J0': -.156, 'F1_J1': -.556, 'F1_J2': .564,
        'F1_J3': -.479, 'F2_J0': .154, 'F2_J1': -.556, 'F2_J2': .564, 'F2_J3': -.48}
HAND = hand_bench.Hand(label='DEX-EE', finger_joints=FINGER_JOINTS, root_link=BASE, grip=GRIP, mount_xyz=MOUNT_XYZ,
                       mount_rpy=MOUNT_RPY, effort=FINGER_EFFORT, friction=HAND_FRICTION, home=tuple(HOME.items()),
                       spawn_at_home=True)
identifier = HAND.identifier


def _quaternion(node):
    """A node's rotation (quat, or the source's one x-axis euler) as a unit w x y z."""
    if node.get('euler'):
        x, y, z = (float(v) for v in node.get('euler').split())
        if y or z:
            raise ValueError('Unexpected DEX-EE euler: '+node.get('euler'))
        return (math.cos(x/2), math.sin(x/2), 0., 0.)
    q = [float(v) for v in node.get('quat', '1 0 0 0').split()]
    n = math.sqrt(sum(v*v for v in q))
    return tuple(v/n for v in q)


def _product(a, b):
    return (a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
            a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0])


def _rpy(q):
    """Unit w x y z -> URDF fixed-axis roll pitch yaw."""
    w, x, y, z = q
    pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
    if abs(abs(pitch)-math.pi/2) < 1e-6:
        return (2*math.atan2(x, w), pitch, 0.)
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)), pitch, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def _origin(parent, node, q):
    ET.SubElement(parent, 'origin', xyz=node.get('pos', '0 0 0'), rpy='%.9g %.9g %.9g' % _rpy(q))


def _link(robot, name, body, assets):
    """The body as a link: its compiled inertia, visual meshes and collision meshes."""
    link = ET.SubElement(robot, 'link', name=name)
    mass, centre, inertia = INERTIALS[name if name == BASE else name.split('_', 1)[1]]
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'origin', xyz='%g %g %g' % centre, rpy='0 0 0')
    ET.SubElement(inertial, 'mass', value='%.9g' % mass)
    ET.SubElement(inertial, 'inertia', **{k: '%g' % v for k, v in zip(('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'), inertia)})
    if not math.isclose(sum(float(g.get('mass', 0)) for g in body.findall('geom')), mass):
        raise ValueError('Unexpected DEX-EE mass: '+name)
    files, colours = assets
    for number, geom in enumerate(g for g in body.findall('geom') if g.get('mesh')):
        filename, reference = files[geom.get('mesh')]
        element = ET.SubElement(link, 'collision' if geom.get('name').endswith('_col') else 'visual')
        # MuJoCo stores the mesh turned back by its refquat.
        _origin(element, geom, _product(_quaternion(geom), (reference[0], *(-v for v in reference[1:]))))
        ET.SubElement(ET.SubElement(element, 'geometry'), 'mesh', filename=filename)
        if element.tag == 'visual':
            material = ET.SubElement(element, 'material', name='%s_%d' % (name, number))
            ET.SubElement(material, 'color', rgba=colours.get(geom.get('material'), '0.5 0.5 0.5 1'))
    return link


def _joint(robot, name, kind, parent, child, xyz, q):
    joint = ET.SubElement(robot, 'joint', name=name, type=kind)
    ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link=child)
    ET.SubElement(joint, 'origin', xyz=xyz, rpy='%.9g %.9g %.9g' % _rpy(q))
    return joint


def source_urdf(mjcf_text):
    """shadow_dexee.xml text -> plain URDF text, mesh paths relative to the Menagerie shadow_dexee directory."""
    source = ET.fromstring(mjcf_text)
    if source.tag != 'mujoco' or source.get('model') != 'shadow_dexee' or source.find('compiler').get('meshdir') != 'assets':
        raise ValueError('Expected the Menagerie shadow_dexee model')
    files = {}
    for mesh in source.iterfind('asset/mesh'):
        q = [float(v) for v in mesh.get('refquat', '1 0 0 0').split()]
        n = math.sqrt(sum(v*v for v in q))
        files[mesh.get('name')] = 'assets/'+mesh.get('file'), tuple(v/n for v in q)
    assets = files, {m.get('name'): m.get('rgba') for m in source.iterfind('asset/material')}
    roots = {body.get('name'): body for body in source.iterfind('worldbody/body')}
    if list(roots) != [BASE, *('%s/' % finger for finger in FINGERS)]:
        raise ValueError('Unexpected DEX-EE roots: %s' % list(roots))
    forces = {a.get('joint'): [float(v) for v in a.get('forcerange').split()] for a in source.iterfind('actuator/plugin')}
    robot = ET.Element('robot', name='shadow_dexee')
    _link(robot, BASE, roots[BASE], assets)
    for finger in FINGERS:
        root = roots[finger+'/']
        body = root.find('body')
        name = body.get('name').replace('/', '_')
        _link(robot, name, body, assets)
        _joint(robot, finger+'_mount', 'fixed', BASE, name, root.get('pos'), _quaternion(root))
        for number in range(4):
            parent, body = name, body.find('body')
            name = body.get('name').replace('/', '_')
            _link(robot, name, body, assets)
            hinge = body.find('joint')
            if hinge.get('name') != '%s/J%d' % (finger, number) or \
                    min(abs(v) for v in forces[hinge.get('name')]) != JOINT_EFFORT[number]:
                raise ValueError('Unexpected DEX-EE joint: '+hinge.get('name'))
            joint = _joint(robot, '%s_J%d' % (finger, number), 'revolute', parent, name, body.get('pos'), _quaternion(body))
            ET.SubElement(joint, 'axis', xyz=hinge.get('axis'))
            lower, upper = hinge.get('range').split()
            ET.SubElement(joint, 'limit', lower=lower, upper=upper, effort='%g' % JOINT_EFFORT[number],
                          velocity='%g' % FINGER_VELOCITY)
            ET.SubElement(joint, 'dynamics', damping=hinge.get('damping'), friction=hinge.get('frictionloss'))
    return ET.tostring(robot, encoding='unicode')


def bench_description(source, mesh_root, name='asset_dexee_bench'):
    """Source MJCF text -> bench URDF text with absolute mesh paths (mesh_root: the shadow_dexee directory)."""
    return hand_bench.bench_description(HAND, source_urdf(source), mesh_root, name)


def articulation(description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift and the hand's twelve joints."""
    return dict(hand_bench.articulation(HAND, description), isaac_joint_armature=dict(ISAAC_ARMATURE))


# Grasp of the dexee_bench block (40 mm, 100 g, on a 12 mm post), synthesized from the source kinematics
# (hand_grasp_synthesis.synthesize_tripod): the thumb pad on one face at 2.4 N against the two fingers at 1.2 N each,
# 24 mm apart on the other. Home holds the pads 15 mm off the faces, the first stage touches them, the second aims
# past by what the declared servos need for those forces and a third of the block's weight each.
GRASP_STAGES = (
    {'F0_J0': -.001, 'F0_J1': -.921, 'F0_J2': .803, 'F0_J3': -.406, 'F1_J0': -.111, 'F1_J1': -.198, 'F1_J2': .093,
     'F1_J3': -.383, 'F2_J0': .11, 'F2_J1': -.199, 'F2_J2': .095, 'F2_J3': -.384},
    {'F0_J0': -.001, 'F0_J1': -.905, 'F0_J2': .809, 'F0_J3': -.402, 'F1_J0': -.109, 'F1_J1': -.19, 'F1_J2': .096,
     'F1_J3': -.381, 'F2_J0': .108, 'F2_J1': -.19, 'F2_J2': .097, 'F2_J3': -.382})
GRASP_SECONDS = (4., 2.)
GRASP = GRASP_STAGES[-1]


def grasp_stages(simulator):
    """The bench grasp's close stages on *simulator*: the same on every backend."""
    return GRASP_STAGES


GRASP_LIFT = 0.
# The dexee_bench block centre (worlds/dexee_bench.world): 315 mm below the root at the lowest lift.
BENCH_BLOCK = (.115, -.025, .145)
# Carried by an arm (hand_arm): the 4.1 kg hand exceeds the FER's 3 kg payload, so the UR10e (12.5 kg) carries it, the
# base's back (7 mm behind the root) 1 mm below the adapter plate.
ARM = 'ur10e'
ARM_MOUNT_XYZ = (0., 0., -.008)
