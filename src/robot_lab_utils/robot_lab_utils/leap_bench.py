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


# Grasp of the leap_bench block (40 mm, 100 g, centre (0.063, 0.02), on a 12 mm post, top 5.2 mm under the palm),
# designed offline in PyBullet with this contract and the spawner's motor rule (2026-12-17). The gap between the
# thumb and the fingers hanging straight down is about 48 mm, so the block is 40 mm, not the Allegro's 50 mm. The
# thumb swings down beside the block's near face and flexes once (joint 14), then the three fingers fold down past its
# far face (MCP at 1.85, distal joints straight) and squeeze it against the thumb. At the servos' 0.35 rad/s the MCP
# joints need about 5 s just to reach the block, so the stages are 6 s and 7 s. Over block placement +-3 mm in x and
# y and hand friction 0.5 and 1.0 the cycle held in 18 of 18 variants once the release opens the fingers before the
# thumb; opening all joints at once knocked the block off its post in 5 of 18. A curled thumb tip (joint 15) sat
# under the block over a wider post and jammed the set-down. See docs/status/evidence/r58-leap-urdf-2026-12-17.
GRASP_STAGES = (
    {'joint_12': 1.57, 'joint_14': .25, 'joint_15': 0.},
    {'joint_1': 1.85, 'joint_2': 0., 'joint_3': 0., 'joint_5': 1.85, 'joint_6': 0., 'joint_7': 0.,
     'joint_9': 1.85, 'joint_10': 0., 'joint_11': 0.})
GRASP_SECONDS = (6., 7.)
GRASP = {name: value for stage in GRASP_STAGES for name, value in stage.items()}
# Isaac grasp, designed with Isaac in the loop on the lab bench (2026-12-20). On Isaac the three fingers folding to
# 1.85 drive the block 6-7 mm in -y into the thumb and force its swing to 1.9 and its roll onto the -0.47 stop (the
# articulation fault of 2026-12-17); it is the grasp, not finger-thumb contact (Isaac imports without self-collision).
# Folding to 1.7 with the thumb rolled 0.3 leaves the thumb where it is commanded and held 3 of 3 cycles; on PyBullet
# any thumb roll drops the block, so PyBullet keeps GRASP_STAGES. See
# docs/status/evidence/r58-isaac-self-collision-2026-12-20.
BACKEND_GRASP_STAGES = {'isaac': (
    {'joint_12': 1.57, 'joint_13': .3, 'joint_14': .25, 'joint_15': 0.},
    {'joint_1': 1.7, 'joint_2': 0., 'joint_3': 0., 'joint_5': 1.7, 'joint_6': 0., 'joint_7': 0.,
     'joint_9': 1.7, 'joint_10': 0., 'joint_11': 0.})}


def grasp_stages(simulator):
    """The bench grasp's close stages on *simulator*: its own declared grasp, else GRASP_STAGES."""
    return BACKEND_GRASP_STAGES.get(simulator, GRASP_STAGES)
GRASP_LIFT = 0.
# Release groups, opened to Home in order: the fingers, then the thumb's flexion, then its swing. While the fingers
# open, the thumb flexion is held at its measured angle (RELEASE_HOLD): it still backs the block, which keeps a block
# sitting 3 mm toward the fingers on its post, but stops squeezing. On Isaac the still-squeezing thumb pushed the
# released block 5 mm to the same rest pose in each of three runs (2026-12-17).
RELEASE_STAGES = (tuple('joint_%d' % i for i in range(12)), ('joint_14', 'joint_15'), ('joint_12', 'joint_13'))
RELEASE_SECONDS = (4., 3., 4.)
RELEASE_HOLD = (('joint_14', 'joint_15'), (), ())
