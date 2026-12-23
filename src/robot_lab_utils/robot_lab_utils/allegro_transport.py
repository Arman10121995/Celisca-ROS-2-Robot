"""The bench Allegro (allegro_bench) with the grasp an arm carries and sets down (R5.8, 2026-12-23).

The bench grasp needs the middle finger stopped by the post's side; lifted off the post, that finger curls under the
block, so an arm cannot set the block down again (Isaac, 2026-12-23). Here nothing reaches under the block: the thumb
swings in beside its near face, unflexed; the fingers fold straight down past its far face; then the thumb flexes and
squeezes. The closed hand clears a 30 mm post straight up, so it needs no side exit.

Designed offline in PyBullet on the 30 mm post at the source mass, over block placement +-3 mm in x and y and hand
friction 0.5 and 1.0: 17 of 18 variants with the hand's own links colliding (as on Isaac) and 17 of 18 without (as on
PyBullet), one grasp for both. See docs/status/evidence/r58-allegro-arm-transport-2026-12-23/design.
"""
from robot_lab_utils.allegro_bench import (  # noqa: F401
    ARM_MOUNT_XYZ, FINGER_JOINTS, GRASP_LIFT, GRIP, HAND, LIFT)

GRASP_STAGES = (
    {'joint_12_0': 1.3, 'joint_13_0': .2, 'joint_14_0': 0., 'joint_15_0': 0.},
    {'joint_1_0': 1.5, 'joint_2_0': 0., 'joint_3_0': 0., 'joint_5_0': 1.5, 'joint_6_0': 0., 'joint_7_0': 0.,
     'joint_9_0': 1.5, 'joint_10_0': 0., 'joint_11_0': 0.},
    {'joint_14_0': .9, 'joint_15_0': .9})
GRASP_SECONDS = (6., 7., 5.)
GRASP = {name: value for stage in GRASP_STAGES for name, value in stage.items()}


def grasp_stages(simulator):
    """The close stages on *simulator*: the same on every backend."""
    return GRASP_STAGES


# The block centre against which the grasp was designed: 6 mm further ahead than the allegro_bench world's block, so
# no bench world holds it there; the arm places the hand over the block.
BENCH_BLOCK = (.081, 0., .2813)
# Release groups, opened to Home in order: the fingers while the thumb is held at its measured angle, then the thumb's
# flexion, then its swing.
RELEASE_STAGES = (tuple('joint_%d_0' % i for i in (1, 2, 3, 5, 6, 7, 9, 10, 11)), ('joint_14_0', 'joint_15_0'),
                  ('joint_12_0', 'joint_13_0'))
RELEASE_SECONDS = (4., 3., 4.)
RELEASE_HOLD = (('joint_13_0', 'joint_14_0', 'joint_15_0'), (), ())
