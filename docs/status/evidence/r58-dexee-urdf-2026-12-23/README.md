# R5.8 / I8: the Shadow DEX-EE hand on PyBullet and Isaac (2026-12-23)

**Result: PyBullet 3/3 and Isaac 3/3.** The DEX-EE is the last of the lab's hands to run on the URDF hand bench.

Implemented, experimental; no physical qualification. The robot is `asset_dexee_bench`, identity `d8bf31bb`.

## Source and licence

| Part | Source | Licence |
|---|---|---|
| Hand links, joints, ranges, damping, friction, armature, masses, meshes | MuJoCo Menagerie `shadow_dexee` at `4d038b3f` | Apache-2.0 (Shadow Robot Company) |

The source is a MuJoCo model (MJCF): a base and three identical fingers with four joints each. The lab reads it as data
and writes a URDF with the same links and joints. These parts differ from the source:

- **Servos.** The source's own controllers have no URDF form. The lab servo rule replaces them, limited to the smaller
  side of each source force range (0.53, 0.35, 0.52 and 0.30 N·m from base to tip).
- **Gravity.** The source cancels the fingers' weight. A URDF cannot, so here the servos carry it.
- **Inertias.** The source gives each body a mass only. The lab declares the inertias MuJoCo derives from the meshes.

Install: `scripts/provision_hand_bench.py dexee --download`.

## What was built

- **The fixture (`dexee_bench`).** A loose 40 mm, 100 g block on a 12 mm post.
- **The grasp.** A tripod: the thumb pushes with 2.4 N against two fingers of 1.2 N each, 24 mm apart. These are design
  values, not measured forces. All fingers close together from 15 mm off the block's faces.
- **The start pose.** With every joint at zero a fingertip would be inside the block, so the hand starts open
  (`spawn_at_home`).

## Results

| Run | Grasp shift (10 mm) | Rise (50 ± 10 mm) | Hold tilt (0.15 rad) | Release motion (5 mm) | Result |
|---|---|---|---|---|---|
| pybullet-1 | 4.1 mm | 50.3 mm | 0.0061 | 1.8 mm | pass |
| pybullet-2 | 2.8 mm | 50.3 mm | 0.0179 | 1.3 mm | pass |
| pybullet-3 | 4.3 mm | 50.2 mm | 0.0025 | 2.0 mm | pass |
| isaac-1 | 2.0 mm | 48.8 mm | 0.0057 | 0.0 mm | pass |
| isaac-2 | 2.3 mm | 48.2 mm | 0.0153 | 0.2 mm | pass |
| isaac-3 | 2.3 mm | 48.2 mm | 0.0159 | 0.1 mm | pass |

## Limits

- One block, one pose, one fixture. No contact force is recorded; the pass is judged by simulator truth.
- The servo limits, speed and friction (1.0) are declared values, not measurements of a real hand.
- Neither spawner simulates contact between the hand's own links.
- MuJoCo keeps its own native DEX-EE (Menagerie); this bench has no MuJoCo run.

## Files

- `run_case.sh`, `run_round.sh`, `progress.txt`, `results/`.
- The arm that carries this hand: [transport round](../r58-dexee-arm-transport-2026-12-23/README.md).

Every build, test and cycle took the physics lock.
