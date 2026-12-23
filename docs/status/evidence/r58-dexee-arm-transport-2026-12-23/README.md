# R5.8 arm transport: the DEX-EE hand on PyBullet and Isaac (2026-12-23)

**Result: PyBullet 3/3 and Isaac 3/3.** The Shadow DEX-EE hand on a Universal Robots UR10e picks the 40 mm, 100 g
block off one post, carries it 0.3 m to a second post, releases it and returns home, judged by simulator truth.

Implemented, experimental; no physical qualification. The robot is `asset_dexee_ur10e`, identity `6fcf4aad`.

## What was built

- **The robot.** The [bench hand](../r58-dexee-urdf-2026-12-23/README.md) under a lab adapter plate on the UR10e, with
  the same grasp, servos and Isaac joint armature. Installed by `scripts/provision_hand_arm.py dexee --download`.
- **Why the UR10e.** The hand weighs 4.1 kg, more than the Franka FER's 3 kg payload. The UR10e carries 12.5 kg.
- **The fixture (`dexee_ur10e_transport`).** Two posts 0.3 m apart.
- **The release.** All fingers open together, as on the bench.

The arm, planner, runner and checks are those of the
[Shadow Hand round](../r58-shadow-arm-transport-2026-12-23/README.md).

## The round

| Run | Grasp shift (10 mm) | Rise (50 ± 10 mm) | Hold tilt (0.15 rad) | Carry error (15 mm) | Placed error (10 mm) | Release motion (5 mm) | Transport | Result |
|---|---|---|---|---|---|---|---|---|
| pybullet-1 | 2.9 mm | 50.3 mm | 0.0195 | 0.5 mm | 0.5 mm | 1.4 mm | 300.9 mm | pass |
| pybullet-2 | 2.6 mm | 50.3 mm | 0.0232 | 0.6 mm | 0.6 mm | 1.4 mm | 300.8 mm | pass |
| pybullet-3 | 3.8 mm | 50.2 mm | 0.0073 | 0.2 mm | 0.1 mm | 1.6 mm | 301.5 mm | pass |
| isaac-1 | 1.8 mm | 47.3 mm | 0.0549 | 0.9 mm | 0.9 mm | 0.5 mm | 299.4 mm | pass |
| isaac-2 | 1.6 mm | 47.2 mm | 0.0769 | 0.9 mm | 2.4 mm | 2.6 mm | 301.0 mm | pass |
| isaac-3 | 1.5 mm | 47.2 mm | 0.0734 | 0.9 mm | 1.7 mm | 1.8 mm | 300.5 mm | pass |

No articulation fault.

## From the GUI

`scripts/qualify_hand_transport_gui.py` opens the real window on a virtual display, selects the robot, its map and
Display, presses Run and then **Run transport** (`run_gui.sh`; reports in `results/gui-*.json`). One run each:

| Run | Result |
|---|---|
| PyBullet | pass: block moved 301 mm, set down 0.6 mm from its target |
| Isaac | pass: 301 mm, 3.1 mm |
| PyBullet, **Stop transport** during the carry | pass: the cycle ended, and the joints moved at most 0.0003 rad afterwards |

After each full cycle the panel refused a second run, as intended.

## Limits

- One block, one pair of posts, one speed. The judged cycle uses the simulator's block pose, not a camera.
- No contact force is recorded; the grip force follows from the declared finger servos.
- Neither backend simulates contact between the robot's own links. The planner checks the hand against the arm.
- MuJoCo has no run of this robot.

## Files

- `run_case.sh`, `run_round.sh`, `run_gui.sh`, `progress.txt`, `results/`.
- Run logs: `/workspace/molar/robot_lab_runtime/r58-dexee-arm-transport-20261223/` and
  `/workspace/molar/robot_lab_runtime/r58-dexee-gui-20261223/`.

Every build, test and cycle took the physics lock.
