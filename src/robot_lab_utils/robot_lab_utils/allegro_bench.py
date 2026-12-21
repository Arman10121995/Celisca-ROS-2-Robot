"""Wonik Allegro right hand (dex-urdf URDF) on a lab bench lift, for the URDF backends (R5.8, 2026-12-10).

The source hand is unchanged apart from its names: its sixteen revolute joints, limits, inertias and collisions
are kept, and dotted link/joint names (joint_0.0) become valid identifiers (joint_0_0), because the Isaac URDF
importer renames them and USD prim and material paths refuse dots (2026-12-10). The bench, lift and lab servo rule
are shared with the other bench hands (hand_bench).
"""
import math

from robot_lab_utils import hand_bench
from robot_lab_utils.hand_bench import LIFT, LIFT_EFFORT, LIFT_RANGE, LIFT_VELOCITY, MOUNT_HEIGHT, servo  # noqa: F401

FINGER_JOINTS = tuple('joint_%d_0' % i for i in range(16))
# The palm-down mount: base_link +z (finger direction) to world +x, base_link +x (palm normal) to world -z.
MOUNT_RPY = (0., math.pi/2, 0.)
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
# The palm boxes reach 0.11 m behind base_link along its -z, i.e. world -x after the mount rotation.
HAND = hand_bench.Hand(label='Allegro', finger_joints=FINGER_JOINTS, root_link='base_link', grip=GRIP,
                       mount_xyz=(.095, 0., 0.), mount_rpy=MOUNT_RPY, effort=FINGER_EFFORT, friction=HAND_FRICTION)
identifier = HAND.identifier


def bench_description(source_urdf, mesh_root, name='asset_allegro_bench'):
    """Source Allegro URDF text -> bench URDF text with absolute mesh paths."""
    return hand_bench.bench_description(HAND, source_urdf, mesh_root, name)


def articulation(description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift and the sixteen source finger joints."""
    return hand_bench.articulation(HAND, description)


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
# PyBullet grasp (2026-12-20): the flatter hold found offline on 2026-12-19 - finger middle and distal 0.4, thumb
# 0.8/0.4/1.2/1.2 - held the block at 0.075 rad in the lab on PyBullet 3/3 (GRASP_STAGES 0.12-0.14, limit 0.15) and
# 10 of 15 offline placements (GRASP_STAGES 6), but failed on Isaac 0/3, so Isaac keeps GRASP_STAGES. See
# docs/status/evidence/r58-allegro-grasp-margin-2026-12-19 and r58-isaac-self-collision-2026-12-20.
BACKEND_GRASP_STAGES = {'pybullet': (
    {'joint_1_0': 1.57, 'joint_2_0': .4, 'joint_3_0': .4, 'joint_5_0': 1.57, 'joint_6_0': .4, 'joint_7_0': .4,
     'joint_9_0': 1.57, 'joint_10_0': .4, 'joint_11_0': .4},
    {'joint_12_0': .8, 'joint_13_0': .4, 'joint_14_0': 1.2, 'joint_15_0': 1.2})}


def grasp_stages(simulator):
    """The bench grasp's close stages on *simulator*: its own declared grasp, else GRASP_STAGES."""
    return BACKEND_GRASP_STAGES.get(simulator, GRASP_STAGES)


GRASP_LIFT = 0.
# The allegro_bench block centre (worlds/allegro_bench.world), against which GRASP_STAGES were designed.
BENCH_BLOCK = (.075, 0., .2813)
# Hand root under the arm adapter plate (hand_arm), in the level adapter frame: the palm's back (base_link -x face,
# x -0.0297; its boxes span z -0.0952 to -0.0006 and y +-0.056) centred on the plate, 1 mm below it.
ARM_MOUNT_XYZ = (.048, 0., -.0307)
