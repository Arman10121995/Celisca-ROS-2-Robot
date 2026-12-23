"""LEAP Hand right (dex-urdf URDF) on the lab bench lift, for the URDF backends (R5.8, 2026-12-17).

The source hand is unchanged apart from its joint names: its sixteen revolute joints, limits (0.95 Nm, 8.48 rad/s),
inertias, box collisions and tip meshes are kept. The source names its joints '0'..'15'; USD prim names cannot
start with a digit, so the bench calls them joint_0..joint_15. The bench, lift and lab servo rule are shared with
the other bench hands (hand_bench).
"""
import math

from robot_lab_utils import hand_bench
from robot_lab_utils.hand_bench import LIFT  # noqa: F401

FINGER_JOINTS = tuple('joint_%d' % i for i in range(16))
# Per finger (index 0-3, middle 4-7, ring 8-11): the first number is abduction (mcp_joint -> pip), the second the
# MCP flexion (palm -> mcp_joint), then the two distal flexions. Thumb 12-15: swing under the palm, roll, flexions.
# Same frame as the Allegro: fingers along the root's +z, palm normal along +x, so the same mount hangs it palm down.
MOUNT_RPY = (0., math.pi/2, 0.)
# The palm starts 3 mm ahead of the source root along the fingers, so the root sits just ahead of the carriage.
MOUNT_XYZ = (.01, 0., 0.)
# Finger servo effort: the source limit (0.95 Nm, the LEAP hand's Dynamixel servo stall torque class); kept.
FINGER_EFFORT = .95
# Declared contact friction of the hand's links; the source declares none. The same value as the Allegro bench
# (Bullet's default 0.5 per side otherwise). The grasp below is designed to hold at half of it as well.
HAND_FRICTION = 1.
# Flexion channels that hold the object (grip_joints: they keep a bounded squeeze across Stop); the abduction
# joints, the thumb swing and the thumb roll position only.
GRIP = tuple('joint_%d' % i for i in (1, 2, 3, 5, 6, 7, 9, 10, 11, 14, 15))
HAND = hand_bench.Hand(label='LEAP', finger_joints=FINGER_JOINTS, root_link='base', grip=GRIP,
                       mount_xyz=MOUNT_XYZ, mount_rpy=MOUNT_RPY, effort=FINGER_EFFORT, friction=HAND_FRICTION,
                       numeric_prefix='joint_')
identifier = HAND.identifier


def bench_description(source_urdf, mesh_root, name='asset_leap_bench'):
    """Source LEAP URDF text -> bench URDF text with absolute mesh paths."""
    return hand_bench.bench_description(HAND, source_urdf, mesh_root, name)


def articulation(description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift and the sixteen source finger joints."""
    return hand_bench.articulation(HAND, description)


# Grasp of the leap_bench block (40 mm, 100 g, centre (0.063, 0.02), on a 12 mm post, top 5.2 mm under the palm), one
# for both URDF backends. The gap between the thumb and the fingers hanging straight down is about 48 mm, so the block
# is 40 mm, not the Allegro's 50 mm. The thumb swings down beside the block's near face, rolled 0.3 and unflexed, clear
# of it; the three fingers fold down past its far face (MCP 1.7, distal joints straight); then the thumb flexes once
# (joint 14) and squeezes. At the servos' 0.35 rad/s the MCP joints need about 5 s just to reach the block.
# History: the two-stage grasp of 2026-12-17 (thumb at 0.25 before the fingers, MCP at 1.85) held 18 of 18 offline, but
# with 1 kg that Bullet gave each source link without an inertial, five of them on this 1 kg hand. At the source mass it
# drives finger and thumb joints past their bounds, and a thumb flexed first knocks a block 3 mm toward it off its
# post. Isaac used the same final angles as here in two stages from 2026-12-20: folding to 1.85 forced the thumb onto
# its roll stop there. Offline in PyBullet at the source mass this one holds over block placement +-3 mm in x and y and
# hand friction 0.5 and 1.0 in 18 of 18 variants (docs/status/evidence/r58-leap-arm-transport-2026-12-23/design).
GRASP_STAGES = (
    {'joint_12': 1.57, 'joint_13': .3, 'joint_14': 0., 'joint_15': 0.},
    {'joint_1': 1.7, 'joint_2': 0., 'joint_3': 0., 'joint_5': 1.7, 'joint_6': 0., 'joint_7': 0.,
     'joint_9': 1.7, 'joint_10': 0., 'joint_11': 0.},
    {'joint_14': .25})
GRASP_SECONDS = (6., 7., 3.)
GRASP = {name: value for stage in GRASP_STAGES for name, value in stage.items()}


def grasp_stages(simulator):
    """The bench grasp's close stages on *simulator*: the same on every backend."""
    return GRASP_STAGES


GRASP_LIFT = 0.
# The leap_bench block centre (worlds/leap_bench.world), against which the grasp was designed.
BENCH_BLOCK = (.063, .02, .26016)
# Hand root under the arm adapter plate (hand_arm), in the level adapter frame: the palm's back (0.012 above the root;
# the palm spans x -0.002 to 0.100, y -0.058 to 0.063) 1 mm below the plate. The knuckles rise to 0.0245 from x 0.086
# on, so the plate sits toward the wrist end, clear of them and of the arm's last link.
ARM_MOUNT_XYZ = (-.03, -.0025, -.013)
# How the closed hand leaves and enters a support under the block when an arm carries it (hand_transport side exit,
# adapter frame x/y): the fingertips hang 82 mm below the block inside its footprint, so a plate cannot pass them
# vertically; the hand slides +y, which lets the support's stem out between the thumb and the middle finger, and a
# little +x, which keeps the ring finger, folded past the block beside its -y face, off the plate.
SIDE_EXIT = (.03, .1)
# Release groups, opened to Home in order: the fingers, then the thumb's flexion, then its swing. While the fingers
# open, the thumb flexion is held at its measured angle (RELEASE_HOLD): it still backs the block, which keeps a block
# sitting 3 mm toward the fingers on its post, but stops squeezing. On Isaac the still-squeezing thumb pushed the
# released block 5 mm to the same rest pose in each of three runs (2026-12-17).
RELEASE_STAGES = (tuple('joint_%d' % i for i in range(12)), ('joint_14', 'joint_15'), ('joint_12', 'joint_13'))
RELEASE_SECONDS = (4., 3., 4.)
RELEASE_HOLD = (('joint_14', 'joint_15'), (), ())
