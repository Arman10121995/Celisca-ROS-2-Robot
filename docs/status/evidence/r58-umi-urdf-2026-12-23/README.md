# R5.8 / I8: the UMI gripper on PyBullet and Isaac (2026-12-23)

**Result: PyBullet 3/3 and Isaac 3/3.** The first two Isaac runs never started: the lab's Isaac spawner refused the
gripper's joint armature. The UMI is the first hand with sliding fingers on the lab's URDF hand bench.

Implemented, experimental; no physical qualification. The robot is `asset_umi_bench`, identity `4bce17a1`.

## Source and licence

| Part | Source | Licence |
|---|---|---|
| Gripper links, slides, ranges, finger inertias, damping, armature, meshes | MuJoCo Menagerie `umi_gripper` at `4d038b3f` | MIT (Columbia Artificial Intelligence and Robotics Lab) |

The source is a MuJoCo model (MJCF). The lab reads it as data and writes a URDF with the same base and two finger
holders. These parts differ from the source:

- **Left out:** the six free joints that position the gripper (the bench lift or the arm carries it), and the screws,
  mirrors, markers and rail block, which are visual only.
- **Left out:** the 100 N/m spring that opens each finger. URDF has no joint spring.
- **Base mass.** The source authors no base inertia. MuJoCo derives 1.56 kg from the collision meshes, and the lab
  declares that value.

Install: `scripts/provision_hand_bench.py umi --download`.

## What was built

- **Sliding fingers on a hand bench.** `hand_bench` now accepts prismatic finger joints.
- **Two equal servos.** The source pulls both fingers with one tendon. The lab gives each slide the same declared servo:
  20 N limit, 0.05 m/s, 6 to 8 N of squeeze at the grasp target.
- **The fixture (`umi_bench`).** A loose 40 mm, 100 g block on a 12 mm post.
- **The grasp.** Two stages: both slides to 19 mm, 2.7 mm short of the block, then to 30 mm, 8 mm past it, so the
  servos squeeze. The release opens both.

## Why Isaac failed first

- **Symptom.** `isaac-1` and `isaac-2` ended with "no articulation state or block truth". The robot never spawned.
- **Cause.** The spawner refused any joint armature above 0.01. That limit is for hinges, in kg m². On a slide the
  armature is a mass in kg, and the source's value is 0.1 kg.
- **Fix.** The spawner reads the joint type: hinges keep 0.01 kg m², slides may have up to 1 kg
  (`test_isaac_slide_armature_is_a_mass`). The robot and the pass limits did not change.

## Results

| Run | Grasp shift (10 mm) | Rise (50 ± 10 mm) | Hold tilt (0.15 rad) | Release motion (5 mm) | Result |
|---|---|---|---|---|---|
| pybullet-1, 2, 3 | 0.0 mm | 50.0 mm | 0.0000 | 0.0 mm | pass, each |
| isaac-1, isaac-2 | - | - | - | - | **fail**: the robot was refused |
| isaac-4, 5, 6 | 0.0 mm | 49.8 mm | 0.0001 | 0.0 mm | pass, each |

There is no `isaac-3`: it was stopped before it ran, to fix the spawner. The motions are below 0.05 mm because the flat
pads close on the block symmetrically and it starts centred. A block placed off centre was not measured.

## Limits

- One block, one centred pose, one fixture. No contact force is recorded; the pass is judged by simulator truth.
- The slide effort, speed and friction (1.0) are declared values, not measurements of a real gripper. The real UMI
  fingers are soft; the source models them as rigid.
- Neither spawner simulates contact between the robot's own links.
- MuJoCo keeps its own native UMI (Menagerie); this bench has no MuJoCo run.

## Files

- `run_case.sh`, `run_round.sh`, `progress.txt`, `results/`.
- The arm that carries this gripper: [transport round](../r58-umi-arm-transport-2026-12-23/README.md).
