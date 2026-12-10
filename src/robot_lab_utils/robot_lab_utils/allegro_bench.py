"""Wonik Allegro right hand (dex-urdf URDF) on a lab bench lift, for the URDF backends (R5.8, 2026-12-10).

The source hand is unchanged apart from its names: its sixteen revolute joints, limits, inertias and collisions
are kept, and dotted link/joint names (joint_0.0) become valid identifiers (joint_0_0), because the Isaac URDF
importer renames them and USD prim and material paths refuse dots (2026-12-10). The lab adds a
fixed post anchored to 'world' (so every bridge welds it, urdf_base.fixed_to_world) and one prismatic lift joint
that carries the hand palm-down with its fingers along world +x, so it can take an object from a pedestal from
above and lift it. The lift and the finger servos are declared lab adapters (urdf_lab_servos rule: kp 40 x effort,
kd 8 x sqrt(effort), rate at most 0.35 rad/s or m/s), not Allegro motor models.
"""
import math
import xml.etree.ElementTree as ET

FINGER_JOINTS = tuple('joint_%d_0' % i for i in range(16))
LIFT = 'hand_lift'
# The palm-down mount: base_link +z (finger direction) to world +x, base_link +x (palm normal) to world -z.
MOUNT_RPY = (0., math.pi/2, 0.)
# Lift carriage origin above the bench floor, and the lift's lab range, effort and rate.
MOUNT_HEIGHT = .32
LIFT_RANGE = (0., .10)
LIFT_EFFORT, LIFT_VELOCITY = 100., .1
# Finger servo effort: the Allegro V4's published maximum joint torque (about 0.70 Nm in vendor listings), inside
# the URDF's 10 Nm limit. PyBullet drives position joints at their full declared effort, so the URDF value would
# shove or crush a 100 g object.
FINGER_EFFORT = .7
# Declared contact friction of the hand's links (the Allegro fingertips are rubber-covered; the source URDF declares
# none, and Bullet's default 0.5 multiplied by the block's 1.0 let the grip slip, 2026-12-10). Written as Gazebo
# <mu1>/<mu2> blocks, which the PyBullet and Isaac bridges read (urdf_contact.gazebo_link_friction).
HAND_FRICTION = 1.
# Flexion channels that hold the object (grip_joints: they keep a bounded squeeze across Stop); the abduction
# joints and the thumb rotation position only.
GRIP = tuple('joint_%d_0' % i for i in (1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15))


def _inertial(link, mass, half):
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'origin', xyz='0 0 0', rpy='0 0 0')
    ET.SubElement(inertial, 'mass', value='%g' % mass)
    ixx = mass*(half[1]**2+half[2]**2)/3; iyy = mass*(half[0]**2+half[2]**2)/3; izz = mass*(half[0]**2+half[1]**2)/3
    ET.SubElement(inertial, 'inertia', ixx='%.6g' % ixx, iyy='%.6g' % iyy, izz='%.6g' % izz, ixy='0', ixz='0', iyz='0')


def _box(link, size, xyz, colour):
    visual = ET.SubElement(link, 'visual')
    ET.SubElement(visual, 'origin', xyz=xyz, rpy='0 0 0')
    ET.SubElement(ET.SubElement(visual, 'geometry'), 'box', size=size)
    material = ET.SubElement(visual, 'material', name='bench_'+link.get('name'))
    ET.SubElement(material, 'color', rgba=colour)


def identifier(name):
    """A source link/joint name as a valid identifier (dots to underscores)."""
    return name.replace('.', '_')


def bench_description(source_urdf, mesh_root, name='asset_allegro_bench'):
    """Source Allegro URDF text -> bench URDF text with absolute mesh paths."""
    source = ET.fromstring(source_urdf)
    names = [element.get('name') for element in (*source.findall('link'), *source.findall('joint'))]
    if len({identifier(n) for n in names}) != len(names):
        raise ValueError('Allegro source names collide once made identifiers')
    for element in (*source.findall('link'), *source.findall('joint')):
        element.set('name', identifier(element.get('name')))
    for joint in source.findall('joint'):
        for end in ('parent', 'child'):
            joint.find(end).set('link', identifier(joint.find(end).get('link')))
        mimic = joint.find('mimic')
        if mimic is not None:
            mimic.set('joint', identifier(mimic.get('joint')))
    joints = {j.get('name'): j for j in source.findall('joint')}
    missing = [j for j in FINGER_JOINTS if j not in joints or joints[j].get('type') != 'revolute']
    if missing:
        raise ValueError('Allegro source joints missing: %s' % missing)
    children = {j.find('child').get('link') for j in source.findall('joint')}
    roots = [link.get('name') for link in source.findall('link') if link.get('name') not in children]
    if roots != ['base_link']:
        raise ValueError('Expected the Allegro root link base_link, found %s' % roots)
    for mesh in source.iter('mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith(('/', 'package://', 'file://')) or '..' in filename:
            raise ValueError('Unexpected Allegro mesh path: '+filename)
        mesh.set('filename', str(mesh_root/filename))
    robot = ET.Element('robot', name=name)
    world = ET.SubElement(robot, 'link', name='world')
    post = ET.SubElement(robot, 'link', name='bench_post')
    _inertial(post, 5., (.02, .02, MOUNT_HEIGHT/2))
    _box(post, '0.04 0.04 %g' % (MOUNT_HEIGHT+.12), '-0.16 0 %g' % (-(MOUNT_HEIGHT-.12)/2), '0.35 0.35 0.38 1')
    _box(post, '0.18 0.04 0.03', '-0.08 0 0.06', '0.35 0.35 0.38 1')
    joint = ET.SubElement(robot, 'joint', name='bench_post_mount', type='fixed')
    ET.SubElement(joint, 'parent', link=world.get('name')); ET.SubElement(joint, 'child', link='bench_post')
    ET.SubElement(joint, 'origin', xyz='0 0 %g' % MOUNT_HEIGHT, rpy='0 0 0')
    carriage = ET.SubElement(robot, 'link', name='hand_carriage')
    _inertial(carriage, .3, (.02, .02, .02))
    _box(carriage, '0.03 0.05 0.05', '-0.0225 0 0', '0.2 0.2 0.22 1')
    joint = ET.SubElement(robot, 'joint', name=LIFT, type='prismatic')
    ET.SubElement(joint, 'parent', link='bench_post'); ET.SubElement(joint, 'child', link='hand_carriage')
    ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 0'); ET.SubElement(joint, 'axis', xyz='0 0 1')
    ET.SubElement(joint, 'limit', lower='%g' % LIFT_RANGE[0], upper='%g' % LIFT_RANGE[1],
                  effort='%g' % LIFT_EFFORT, velocity='%g' % LIFT_VELOCITY)
    ET.SubElement(joint, 'dynamics', damping='0', friction='0')
    for element in source:
        robot.append(element)
    for link in source.findall('link'):
        if link.find('collision') is not None:
            gazebo = ET.SubElement(robot, 'gazebo', reference=link.get('name'))
            for tag in ('mu1', 'mu2'):
                ET.SubElement(gazebo, tag).text = '%g' % HAND_FRICTION
    joint = ET.SubElement(robot, 'joint', name='hand_mount', type='fixed')
    ET.SubElement(joint, 'parent', link='hand_carriage'); ET.SubElement(joint, 'child', link='base_link')
    # The palm boxes reach 0.11 m behind base_link along its -z, i.e. world -x after the mount rotation.
    ET.SubElement(joint, 'origin', xyz='0.095 0 0', rpy='%g %g %g' % MOUNT_RPY)
    return ET.tostring(robot, encoding='unicode')


def servo(effort, velocity):
    """The declared lab servo for a source joint limit (urdf_lab_servos rule)."""
    return dict(mode='position', effort=float(effort), max_velocity=min(.35, float(velocity)),
                kp=40.*float(effort), kd=round(8.*math.sqrt(float(effort)), 6))


def articulation(description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift and the sixteen source finger joints."""
    joints = {j.get('name'): j for j in ET.fromstring(description).findall('joint')}
    entries = {}
    for name in (LIFT, *FINGER_JOINTS):
        limit = joints[name].find('limit')
        effort = float(limit.get('effort')) if name == LIFT else min(FINGER_EFFORT, float(limit.get('effort')))
        entries[name] = dict(servo(effort, limit.get('velocity')),
                             lower=float(limit.get('lower')), upper=float(limit.get('upper')))
    home = {name: min(max(0., spec['lower']), spec['upper']) for name, spec in entries.items()}
    home[LIFT] = LIFT_RANGE[1]
    return dict(schema='robot_lab.urdf_articulation.v1', panel='arm', home=home, joints=entries, couplings={},
                grip_joints=list(GRIP))


# Grasp of the allegro_bench block (50 mm, 100 g, centre 75 mm ahead of the mount, top 2 mm under the palm), designed
# offline in PyBullet with this contract and the spawner's motor rule (2026-12-10). Index, middle and ring fingers
# fold down past the block's far face (proximal at its 1.57 rad, middle and distal 0.6), then the thumb closes under
# the palm on its near face. The stages run in order: closing all joints at once let the thumb, which swings in
# from +y, shove the block 28 mm sideways before the fingers held it (Isaac, 2 of 3 runs). A first two-point pinch
# (thumb tip against the middle finger's proximal link) held offline but not in the lab bridge. The grasp tolerates
# only a few millimetres of placement error. See docs/status/evidence/r58-allegro-urdf-2026-12-10.
GRASP_STAGES = (
    {'joint_1_0': 1.57, 'joint_2_0': .6, 'joint_3_0': .6, 'joint_5_0': 1.57, 'joint_6_0': .6, 'joint_7_0': .6,
     'joint_9_0': 1.57, 'joint_10_0': .6, 'joint_11_0': .6},
    {'joint_12_0': .8, 'joint_13_0': .6, 'joint_14_0': 1.5, 'joint_15_0': 1.5})
GRASP = {name: value for stage in GRASP_STAGES for name, value in stage.items()}
GRASP_LIFT = 0.
