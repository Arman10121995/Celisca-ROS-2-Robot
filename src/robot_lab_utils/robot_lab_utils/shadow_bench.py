"""Shadow Hand E3M5 right (dex-urdf URDF) on the lab bench lift, for the URDF backends (R5.8, 2026-12-21).

The source hand is kept: its forearm, two wrist joints and twenty-two finger and thumb joints, with their limits,
inertias and collisions. Only the source's own 'world' link and its fixed 'world_joint' are dropped, so the bench
post carries the forearm. The source URDF drives J1 and J2 of each finger independently; the real hand (and the
lab's native MuJoCo Shadow Hand) couples them through one J0 tendon. The bench keeps the URDF's independent joints
and its grasp commands them. The bench, lift and lab servo rule are shared with the other bench hands (hand_bench).
"""
import math

from robot_lab_utils import hand_bench
from robot_lab_utils.hand_bench import LIFT  # noqa: F401

WRIST_JOINTS = ('WRJ2', 'WRJ1')
FINGER_JOINTS = (*WRIST_JOINTS,
                 *('%sJ%d' % (finger, k) for finger in ('FF', 'MF', 'RF') for k in (4, 3, 2, 1)),
                 *('LFJ%d' % k for k in (5, 4, 3, 2, 1)),
                 *('THJ%d' % k for k in (5, 4, 3, 2, 1)))
# The forearm frame: fingers along +z, the palm facing -y, the thumb toward +x (the source's world_joint turns it a
# quarter about z). This mount, the source turn followed by the other bench hands' pitch, hangs it palm down with
# the fingers along world +x and the thumb toward world +y.
MOUNT_RPY = (math.pi/2, 0., math.pi/2)
# The forearm root sits just ahead of the carriage; the palm is 0.25 m further along +x.
MOUNT_XYZ = (.01, 0., 0.)
# Finger servo effort: the source finger limit (2 Nm); the thumb joints keep their own lower limits (THJ1 1 Nm).
FINGER_EFFORT = 2.
# The wrist joints carry the palm and the held object: declared at 10 Nm, the source WRJ2 limit (WRJ1 30 Nm).
WRIST_EFFORT = 10.
# Declared contact friction of the hand's links; the source declares none. The same value as the other bench hands.
HAND_FRICTION = 1.
# Isaac rotor inertia on every hand joint (kg m^2): the MuJoCo Menagerie Shadow Hand's joint armature (right_hand.xml,
# class right_hand). Without it PhysX held the 17 g middle links 0.25 rad under Home at 32 solver iterations; with
# it every joint holds Home within 0.014 rad (docs/status/evidence/r58-shadow-isaac-hold-2026-12-21). PyBullet,
# which passes with its solver iterations, keeps the source joints.
ISAAC_ARMATURE = 2e-4
# Flexion channels that hold the object (grip_joints: they keep a bounded squeeze across Stop); the wrist, the
# finger abductions (J4, LFJ5) and the thumb's rotation (THJ5) position only.
GRIP = (*('%sJ%d' % (finger, k) for finger in ('FF', 'MF', 'RF', 'LF') for k in (3, 2, 1)), 'THJ4', 'THJ3', 'THJ2', 'THJ1')
HAND = hand_bench.Hand(label='Shadow', finger_joints=FINGER_JOINTS, root_link='forearm', grip=GRIP,
                       mount_xyz=MOUNT_XYZ, mount_rpy=MOUNT_RPY, effort=FINGER_EFFORT, friction=HAND_FRICTION,
                       efforts=tuple((name, WRIST_EFFORT) for name in WRIST_JOINTS), source_world_joint='world_joint')
identifier = HAND.identifier

# The bench grasp (map shadow_bench: a 30 mm, 100 g block whose top is 40 mm under the palm at lift 0), designed
# offline on PyBullet with the profile's solver iterations. Inverse kinematics puts the first and middle fingertip
# pads 16 mm apart on the block's +x face and the thumb tip pad on its -x face, each at least 0.1 rad inside the joint
# limits. Every digit first takes a pre-shape 10 mm outside the faces, then all squeeze together to 1 mm inside them:
# closing the fingers before the thumb pushed the block off its post. The ring and little fingers and the wrist stay
# at Home; opening is the default release (every grasp joint to Home at once). The grasp was designed for a block
# 1 mm nearer the thumb than the world places it: offline, placements up to 2 mm toward the fingers passed and 2 mm
# toward the thumb failed. See docs/status/evidence/r58-shadow-urdf-2026-12-21/README.md.
GRASP_STAGES = (
    {'FFJ4': .11, 'FFJ3': .956, 'FFJ2': .1, 'FFJ1': .453, 'MFJ4': -.023, 'MFJ3': .998, 'MFJ2': .1, 'MFJ1': .465,
     'THJ5': .879, 'THJ4': 1.121, 'THJ3': .109, 'THJ2': -.598, 'THJ1': -.161},
    {'FFJ4': .125, 'FFJ3': .913, 'FFJ2': .57, 'FFJ1': .1, 'MFJ4': -.025, 'MFJ3': .951, 'MFJ2': .592, 'MFJ1': .1,
     'THJ5': .947, 'THJ4': 1.121, 'THJ3': .081, 'THJ2': -.598, 'THJ1': -.161},
)
GRASP_SECONDS = (6., 4.)
GRASP = {name: value for stage in GRASP_STAGES for name, value in stage.items()}
# Isaac grasp, designed with Isaac in the loop once the armature held the fingers at their targets (2026-12-21). On
# Isaac the bench grasp's thumb tip, extended to -0.161, does not load the block (0.02 N): the fingers push it 1.5 mm
# toward the thumb and it never rises. Flexing the thumb tip (THJ1) to 0.05 in the squeeze presses the block at 3-4 N.
# Offline on Isaac it held and released the block at the world pose and 1 mm off in x and y, 5 of 5, with THJ1 from 0
# to 0.1; at 0.2 the release moved the block over 5 mm. PyBullet keeps GRASP_STAGES. See
# docs/status/evidence/r58-shadow-isaac-hold-2026-12-21/README.md.
BACKEND_GRASP_STAGES = {'isaac': (GRASP_STAGES[0], dict(GRASP_STAGES[1], THJ1=.05))}
GRASP_LIFT = 0.
# The block's place in the shadow_bench world, the reference of the grasp (hand_arm.adapter_offset).
BENCH_BLOCK = (.361, .02, .2317)
# Carried by an arm (hand_arm): the 4.7 kg hand exceeds the FER's 3 kg payload, so the UR10e (12.5 kg) carries it, with
# the adapter plate on the forearm's back, over its centre.
ARM = 'ur10e'
ARM_MOUNT_XYZ = (-.114, 0., -.0675)


def grasp_stages(simulator):
    """The bench grasp's close stages on *simulator*: its own declared grasp, else GRASP_STAGES."""
    return BACKEND_GRASP_STAGES.get(simulator, GRASP_STAGES)


def bench_description(source_urdf, mesh_root, name='asset_shadow_bench'):
    """Source Shadow Hand URDF text -> bench URDF text with absolute mesh paths."""
    return hand_bench.bench_description(HAND, source_urdf, mesh_root, name)


def articulation(description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift, the wrist and the finger and thumb joints."""
    return dict(hand_bench.articulation(HAND, description),
                isaac_joint_armature={name: ISAAC_ARMATURE for name in FINGER_JOINTS})
