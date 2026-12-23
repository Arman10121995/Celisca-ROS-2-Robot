# R5.8 / I8: the Robotiq 2F-85 on PyBullet and Isaac (2026-12-23)

**Result: PyBullet 3/3 and Isaac 3/3 on the final contract.** Isaac first passed 2/3, because the gripper's linkage
was soft. The Robotiq 2F-85 is the first coupled gripper on the lab's URDF hand bench: one motor drives six joints.

Implemented, experimental; no physical qualification. The robot is `asset_robotiq_bench`, identity `3e7e4c88`.

## Source and licence

| Part | Source | Licence |
|---|---|---|
| Gripper links, joints, limits, inertias, meshes | `robotiq/robotiq-ros` at `cb741ddb`, `grippers/robotiq_description` | BSD-3-Clause (`grippers/LICENSE`, PickNik Robotics) |
| Joint armature on Isaac | values of MuJoCo Menagerie `robotiq_2f85/2f85.xml` | declared as numbers; no file is copied |

The description is one xacro macro. The lab reads it as data and does not run xacro. It leaves out the ros2_control
block, the base joint to the caller's parent and the fingertips' Gazebo surface blocks (friction 100000).

Install: `scripts/provision_hand_bench.py robotiq --download`.

## What was built

- **Couplings on a hand bench.** `hand_bench.Hand` takes `couplings`, and the five mimic joints follow the left knuckle
  through the articulation interface's existing couplings. Three source mimics have multiplier -1; the lab writes them
  about the opposite axis with multiplier 1, which is the same motion.
- **One declared servo.** The source limit is 50 N·m, about 880 N at a pad. The lab declares 2 N·m, about 35 N, inside
  the 2F-85's published 20-235 N.
- **The fixture (`robotiq_bench`).** A loose 40 mm, 100 g block on a 12 mm post.
- **The grasp.** Two stages: the knuckle to 0.40, near the block, then to 0.55, past it, so the servo squeezes. The
  release opens the knuckle.
- **PyBullet gears.** The contract sets the gear stiffness (`pybullet_gear_erp`) to 0.9. At the default 0.1 a loaded
  fingertip drifted past its 0.8 rad limit and latched a bounds fault.

Offline (`design/`), the grasp held 18 of 18 variants over block placement ±3 mm and friction 0.5 and 1.0.

## Why Isaac failed first

- **Symptom.** The closing gripper pushed the block 3-6 mm sideways, and in one of three runs the release ended
  6.8 mm away from where the block was set down (limit 5 mm). The linkage joints were up to 0.24 rad out of step.
- **Cause.** PhysX makes a mimic joint as stiff as its joints are heavy, at a natural frequency the lab sets to one
  physics step. These links have about 1e-5 kg m² each, so the coupling was almost free.
- **Fix.** The contract declares joint armature on Isaac: 0.005 kg m² on the two knuckles and 0.001 on the other
  linkage joints, the Menagerie model's values. The Shadow Hand needed the same kind of fix. `isaac_joint_armature` now
  also accepts coupled followers. The pass limits and the mimic code did not change.

## Results

| Run | Grasp shift (10 mm) | Rise (50 ± 10 mm) | Hold tilt (0.15 rad) | Release motion (5 mm) | Result |
|---|---|---|---|---|---|
| isaac-1 (no armature) | 3.1 mm | 44.0 mm | 0.109 | 3.5 mm | pass |
| isaac-2 (no armature) | 3.3 mm | 43.5 mm | 0.125 | 2.9 mm | pass |
| isaac-3 (no armature) | 6.1 mm | 47.5 mm | 0.015 | 6.8 mm | **fail**: release |
| isaac-armature-1 | 0.8 mm | 49.4 mm | 0.007 | 0.7 mm | pass |
| isaac-armature-2 | 0.7 mm | 49.4 mm | 0.008 | 0.7 mm | pass |
| isaac-armature-3 | 0.7 mm | 49.4 mm | 0.008 | 0.8 mm | pass |
| pybullet-1 | 0.7 mm | 48.4 mm | 0.031 | 0.5 mm | pass |
| pybullet-2 | 0.7 mm | 48.4 mm | 0.031 | 0.5 mm | pass |
| pybullet-3 | 0.7 mm | 48.4 mm | 0.030 | 0.5 mm | pass |
| pybullet-armature-1 | 0.7 mm | 48.4 mm | 0.031 | 0.5 mm | pass |

The six runs without "armature" in their name (`isaac-1..3`, `pybullet-1..3`) used identity `65e63813`. The armature applies to Isaac
only; `pybullet-armature-1` checks that the new contract leaves PyBullet unchanged.

## Limits

- **No self-collision.** Both spawners import robots without it. With it on, all 18 offline variants fault: the
  linkage's own meshes overlap and force the right knuckle past its bound.
- One block, one pose, one fixture. No contact force is recorded; the pass is judged by simulator truth.
- The knuckle effort, friction and armature are declared values, not measurements of a real gripper.
- MuJoCo keeps its own native Robotiq (Menagerie); this bench has no MuJoCo run.

## Files

- `run_case.sh`, `run_round.sh`, `progress.txt`, `results/`, `design/`.
- The arm that carries this gripper: [transport round](../r58-robotiq-arm-transport-2026-12-23/README.md).
