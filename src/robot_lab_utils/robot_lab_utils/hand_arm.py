"""Bench hands carried by a URDF arm, for arm transport on the URDF backends (R5.8, 2026-12-21).

The same prepared source hand as on the bench (hand_bench.prepared_hand: identifier names, absolute mesh paths,
declared link friction) replaces the arm's own gripper. The arm keeps its source links, joints and limits, minus any
gripper links, with the declared lab servos of the bench (hand_bench.servo, the urdf_lab_servos rule: for the Panda
the installed asset_franka_panda_panda servos) and its source's home. The lab adds one adapter plate, a fixed 10 mm
plate on the flange whose frame is turned half a turn about the flange x axis: with the flange pointing straight
down the adapter frame is level, and the hand hangs from it in its bench orientation (palm down, fingers along the
adapter's +x). Each hand declares where its root sits under the plate (ARM_MOUNT_XYZ in its bench module, the palm's
back centred on the plate), so a hand grasp designed on the bench keeps its pose relative to the object: the arm
places the adapter where the bench lift carried the hand. Lab adapter, not the vendor mount of any hand.
"""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

from robot_lab_utils import franka_fer, hand_bench, ur10e

ADAPTER = 'hand_adapter'
ADAPTER_THICKNESS = .01
ADAPTER_MASS = .2
ADAPTER_SIZE = (.06, .06)


@dataclass(frozen=True)
class Arm:
    """One source arm that can carry a bench hand at its flange."""
    label: str
    joints: tuple          # the arm's revolute joints, base to flange
    flange_link: str       # the frame the adapter plate is fixed to
    home: tuple            # (joint, position) pairs: the source's own ready pose
    dropped_links: tuple = ()   # a source gripper (and frames on it) removed for the hand
    spawn_at_home: bool = False   # start at home: the all-zero pose would put the hand in the floor or the fixture


# Franka Emika Robot (the Panda) from franka_description, without its hand (franka_fer): the flange is fer_link8,
# 0.107 m along fer_link7 z.
FER = Arm(label='Franka FER', joints=franka_fer.JOINTS, flange_link=franka_fer.FLANGE,
          home=tuple(franka_fer.READY.items()))
# Universal Robots UR10e from ur_description, without a gripper (ur10e): 12.5 kg payload, for the hands above the FER's
# 3 kg. At zero it lies stretched out 0.18 m above the floor, where the posts caught the Shadow's thumb on the way home
# (2026-12-23), so it starts at home.
UR10E = Arm(label='Universal Robots UR10e', joints=ur10e.JOINTS, flange_link=ur10e.FLANGE, home=tuple(ur10e.HOME.items()),
            spawn_at_home=True)
ARMS = dict(fer=FER, ur10e=UR10E)


def arm_name(bench):
    """The ARMS name of the arm that carries a bench module's hand: its ARM, else the FER."""
    return getattr(bench, 'ARM', 'fer')


def _adapter(robot, arm):
    link = ET.SubElement(robot, 'link', name=ADAPTER)
    hand_bench._inertial(link, ADAPTER_MASS, (ADAPTER_SIZE[0]/2, ADAPTER_SIZE[1]/2, ADAPTER_THICKNESS/2))
    # The plate lies between the flange and the adapter frame (adapter +z points back up the arm).
    centre = '0 0 %g' % (ADAPTER_THICKNESS/2)
    size = '%g %g %g' % (*ADAPTER_SIZE, ADAPTER_THICKNESS)
    hand_bench._box(link, size, centre, '0.2 0.2 0.22 1')
    collision = ET.SubElement(link, 'collision')
    ET.SubElement(collision, 'origin', xyz=centre, rpy='0 0 0')
    ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=size)
    joint = ET.SubElement(robot, 'joint', name=ADAPTER+'_mount', type='fixed')
    ET.SubElement(joint, 'parent', link=arm.flange_link); ET.SubElement(joint, 'child', link=ADAPTER)
    ET.SubElement(joint, 'origin', xyz='0 0 %g' % ADAPTER_THICKNESS, rpy='%.12g 0 0' % math.pi)


def arm_description(arm, arm_urdf, hand, hand_urdf, hand_mesh_root, mount_xyz, name):
    """Source arm URDF text and source hand URDF text -> one URDF: the arm with the hand on its adapter plate."""
    source = ET.fromstring(arm_urdf)
    links = {link.get('name') for link in source.findall('link')}
    missing = [n for n in (arm.flange_link, *arm.dropped_links) if n not in links]
    if missing:
        raise ValueError('%s source links missing: %s' % (arm.label, missing))
    joints = {j.get('name'): j for j in source.findall('joint')}
    if [j for j in arm.joints if j not in joints or joints[j].get('type') != 'revolute']:
        raise ValueError('%s source arm joints missing' % arm.label)
    world = [j for j in joints.values() if j.find('parent').get('link') == 'world']
    if len(world) != 1 or world[0].get('type') != 'fixed':
        raise ValueError('%s must be welded to world by one fixed joint' % arm.label)
    dropped = set(arm.dropped_links)
    for joint in source.findall('joint'):
        parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
        if child in dropped:
            source.remove(joint)
        elif parent in dropped:
            raise ValueError('%s link %s hangs from the removed gripper' % (arm.label, child))
    for element in list(source):
        if element.tag == 'link' and element.get('name') in dropped:
            source.remove(element)
        elif element.tag == 'gazebo' and element.get('reference') in dropped:
            source.remove(element)
    prepared = hand_bench.prepared_hand(hand, hand_urdf, hand_mesh_root)
    clash = {e.get('name') for e in source if e.tag in ('link', 'joint')} & \
            {e.get('name') for e in prepared if e.tag in ('link', 'joint')} | \
            ({ADAPTER, ADAPTER+'_mount', 'hand_mount'} & ({e.get('name') for e in source} | {e.get('name') for e in prepared}))
    if clash:
        raise ValueError('%s and %s names collide: %s' % (arm.label, hand.label, sorted(clash)))
    robot = ET.Element('robot', name=name)
    for element in source:
        robot.append(element)
    _adapter(robot, arm)
    for element in (*prepared, *hand_bench.friction_blocks(hand, prepared)):
        robot.append(element)
    joint = ET.SubElement(robot, 'joint', name='hand_mount', type='fixed')
    ET.SubElement(joint, 'parent', link=ADAPTER); ET.SubElement(joint, 'child', link=hand.root_link)
    ET.SubElement(joint, 'origin', xyz='%g %g %g' % tuple(mount_xyz), rpy='%g %g %g' % hand.mount_rpy)
    return ET.tostring(robot, encoding='unicode')


def articulation(arm, hand, description, isaac_joint_armature=None):
    """robot_lab.urdf_articulation.v1 contract: the declared lab servos of the arm and hand joints from their source
    limits, the arm at its source home and the hand at its bench home."""
    joints = {j.get('name'): j for j in ET.fromstring(description).findall('joint')}
    if [n for n in arm.joints if n not in joints or joints[n].get('type') != 'revolute']:
        raise ValueError('%s arm joints missing' % arm.label)
    entries = {}
    for name in arm.joints:
        limit = joints[name].find('limit')
        entries[name] = dict(hand_bench.servo(float(limit.get('effort')), limit.get('velocity')),
                             lower=float(limit.get('lower')), upper=float(limit.get('upper')))
    hand_entries = hand_bench.hand_servos(hand, description)
    entries.update(hand_entries)
    home = {}
    for name, value in arm.home:
        if not entries[name]['lower'] <= value <= entries[name]['upper']:
            raise ValueError('%s home %s is outside its source range' % (arm.label, name))
        home[name] = float(value)
    home.update(hand_bench.hand_home(hand_entries, hand.home))
    contract = dict(schema='robot_lab.urdf_articulation.v1', panel='arm', home=home, joints=entries, **hand_bench.hand_couplings(hand),
                    grip_joints=list(hand.grip))
    if arm.spawn_at_home or hand.spawn_at_home:
        contract['spawn_at_home'] = True
    if isaac_joint_armature:
        contract['isaac_joint_armature'] = dict(isaac_joint_armature)
    return contract


def adapter_offset(bench_root, bench_block, mount_xyz):
    """Adapter position relative to the block centre at the bench grasp: the hand root where the bench lift held it
    (bench_root, world) over the bench block (bench_block, world centre), less the root's offset under the plate."""
    return tuple(r-b-m for r, b, m in zip(bench_root, bench_block, mount_xyz))
