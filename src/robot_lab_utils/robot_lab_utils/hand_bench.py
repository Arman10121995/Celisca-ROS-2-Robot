"""Source robot hands on a lab bench lift, for the URDF backends (R5.8; Allegro 2026-12-10, LEAP 2026-12-17,
Shadow 2026-12-21).

The source hand is unchanged apart from its names: its joints, limits, inertias and collisions are kept,
and its link and joint names are made valid identifiers (Isaac's URDF importer renames dotted or numeric names and
USD prim and material paths refuse them, 2026-12-10). A source that welds itself to its own 'world' link (the
Shadow Hand) loses that link and joint, and its child becomes the hand root. The lab adds a fixed post anchored to 'world' (so every
bridge welds it, urdf_base.fixed_to_world) and one prismatic lift joint that carries the hand palm-down with its
fingers along world +x, so it can take an object from a pedestal from above and lift it. The lift and the finger
servos are declared lab adapters (urdf_lab_servos rule: kp 40 x effort, kd 8 x sqrt(effort), rate at most
0.35 rad/s or m/s), not motor models of the hand.
"""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

LIFT = 'hand_lift'
# Lift carriage origin above the bench floor, and the lift's lab range, effort and rate.
MOUNT_HEIGHT = .32
LIFT_RANGE = (0., .10)
LIFT_EFFORT, LIFT_VELOCITY = 100., .1


@dataclass(frozen=True)
class Hand:
    """One source hand on the bench. Joint names are as renamed by identifier()."""
    label: str
    finger_joints: tuple
    root_link: str
    grip: tuple            # flexion channels that keep a bounded squeeze across Stop (grip_joints)
    mount_xyz: tuple       # hand root in the lift carriage frame
    mount_rpy: tuple       # palm-down mount: fingers to world +x, palm normal to world -z
    effort: float          # declared finger servo effort, at most the source limit
    friction: float        # declared contact friction of the hand's collision links (Gazebo <mu1>/<mu2>)
    numeric_prefix: str = ''   # prefix for purely numeric source names (LEAP joints '0'..'15')
    efforts: tuple = ()        # (joint, effort) pairs declared instead of `effort`, each at most the source limit
    source_world_joint: str = ''   # the source's fixed joint from its own 'world' link to the hand root, dropped
    couplings: tuple = ()      # (follower, master) joints one motor drives through the source's own unit <mimic>
    home: tuple = ()           # (joint, position) pairs that differ from zero at home
    spawn_at_home: bool = False   # start at home: the all-zero fingers would close into the object
    gear_erp: float = .1       # PyBullet gear stiffness of the couplings (its default; .9 is close to a rigid linkage)

    def identifier(self, name):
        """A source link/joint name as a valid identifier."""
        name = name.replace('.', '_')
        return self.numeric_prefix+name if self.numeric_prefix and name.isdigit() else name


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


def prepared_hand(hand, source_urdf, mesh_root):
    """Source hand URDF text -> its <robot> element with identifier names and absolute mesh paths, the source's own
    world link dropped (shared by the bench and the arm mount, hand_arm)."""
    source = ET.fromstring(source_urdf)
    if hand.source_world_joint:
        joint = next((j for j in source.findall('joint') if j.get('name') == hand.source_world_joint), None)
        if joint is None or joint.get('type') != 'fixed' or joint.find('parent').get('link') != 'world':
            raise ValueError('%s source joint %s is not a fixed joint from world' % (hand.label, hand.source_world_joint))
        world = next(link for link in source.findall('link') if link.get('name') == 'world')
        if len(world):
            raise ValueError('%s source world link carries geometry or inertia' % hand.label)
        source.remove(joint); source.remove(world)
    names = [element.get('name') for element in (*source.findall('link'), *source.findall('joint'))]
    if len({hand.identifier(n) for n in names}) != len(names):
        raise ValueError('%s source names collide once made identifiers' % hand.label)
    for element in (*source.findall('link'), *source.findall('joint')):
        element.set('name', hand.identifier(element.get('name')))
    for joint in source.findall('joint'):
        for end in ('parent', 'child'):
            joint.find(end).set('link', hand.identifier(joint.find(end).get('link')))
        mimic = joint.find('mimic')
        if mimic is not None:
            mimic.set('joint', hand.identifier(mimic.get('joint')))
    joints = {j.get('name'): j for j in source.findall('joint')}
    missing = [j for j in hand.finger_joints if j not in joints or joints[j].get('type') not in ('revolute', 'prismatic')]
    if missing:
        raise ValueError('%s source joints missing: %s' % (hand.label, missing))
    children = {j.find('child').get('link') for j in source.findall('joint')}
    roots = [link.get('name') for link in source.findall('link') if link.get('name') not in children]
    if roots != [hand.root_link]:
        raise ValueError('Expected the %s root link %s, found %s' % (hand.label, hand.root_link, roots))
    for mesh in source.iter('mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith(('/', 'package://', 'file://')) or '..' in filename:
            raise ValueError('Unexpected %s mesh path: %s' % (hand.label, filename))
        mesh.set('filename', str(mesh_root/filename))
    return source


def friction_blocks(hand, source):
    """The hand's declared link friction as Gazebo <mu1>/<mu2> blocks, read by the PyBullet and Isaac bridges."""
    blocks = []
    for link in source.findall('link'):
        if link.find('collision') is not None:
            gazebo = ET.Element('gazebo', reference=link.get('name'))
            for tag in ('mu1', 'mu2'):
                ET.SubElement(gazebo, tag).text = '%g' % hand.friction
            blocks.append(gazebo)
    return blocks


def bench_description(hand, source_urdf, mesh_root, name):
    """Source hand URDF text -> bench URDF text with absolute mesh paths."""
    source = prepared_hand(hand, source_urdf, mesh_root)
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
    blocks = friction_blocks(hand, source)
    for element in (*source, *blocks):
        robot.append(element)
    joint = ET.SubElement(robot, 'joint', name='hand_mount', type='fixed')
    ET.SubElement(joint, 'parent', link='hand_carriage'); ET.SubElement(joint, 'child', link=hand.root_link)
    ET.SubElement(joint, 'origin', xyz='%g %g %g' % hand.mount_xyz, rpy='%g %g %g' % hand.mount_rpy)
    return ET.tostring(robot, encoding='unicode')


def pybullet_masses(description):
    """Drive keys that keep the description's own mass in PyBullet. Bullet gives every link without an inertial 1 kg:
    the LEAP's four fingertip frames weighed 4 kg, and with the flange frame the FER could not hold them (2026-12-23)."""
    mass = sum(float(m.get('value')) for m in ET.fromstring(description).iterfind('link/inertial/mass'))
    return dict(pybullet_explicit_massless_frames=True, pybullet_expected_mass_kg=round(mass, 6))


def servo(effort, velocity):
    """The declared lab servo for a source joint limit (urdf_lab_servos rule)."""
    return dict(mode='position', effort=float(effort), max_velocity=min(.35, float(velocity)),
                kp=40.*float(effort), kd=round(8.*math.sqrt(float(effort)), 6))


def hand_servos(hand, description):
    """The declared lab servos of the hand's source finger joints, with their source limits."""
    joints = {j.get('name'): j for j in ET.fromstring(description).findall('joint')}
    entries = {}
    declared = dict(hand.efforts)
    for name in hand.finger_joints:
        limit = joints[name].find('limit')
        effort = min(declared.get(name, hand.effort), float(limit.get('effort')))
        entries[name] = dict(servo(effort, limit.get('velocity')),
                             lower=float(limit.get('lower')), upper=float(limit.get('upper')))
    return entries


def hand_couplings(hand):
    """Contract entries of the joints one motor drives through the source's own mimic."""
    entries = dict(couplings={follower: dict(joint=master, multiplier=1., mechanical=True)
                              for follower, master in hand.couplings})
    if hand.couplings:
        entries.update(isaac_mechanical_mimic=True, pybullet_gear_erp=hand.gear_erp)
    return entries


def hand_home(entries, declared=()):
    """Home of the hand joints: the declared (joint, position) pairs, else zero, or the nearest bound when the source
    range excludes zero."""
    home = {name: min(max(0., spec['lower']), spec['upper']) for name, spec in entries.items()}
    for name, value in declared:
        if not entries[name]['lower'] <= value <= entries[name]['upper']:
            raise ValueError('Home of %s is outside its source range' % name)
        home[name] = float(value)
    return home


def articulation(hand, description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift and the hand's source finger joints."""
    limit = next(j for j in ET.fromstring(description).findall('joint') if j.get('name') == LIFT).find('limit')
    entries = {LIFT: dict(servo(float(limit.get('effort')), limit.get('velocity')),
                          lower=float(limit.get('lower')), upper=float(limit.get('upper')))}
    entries.update(hand_servos(hand, description))
    home = hand_home(entries, hand.home)
    home[LIFT] = LIFT_RANGE[1]
    return dict(schema='robot_lab.urdf_articulation.v1', panel='arm', home=home, joints=entries,
                **hand_couplings(hand), **(dict(spawn_at_home=True) if hand.spawn_at_home else {}), grip_joints=list(hand.grip))
