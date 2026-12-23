# R5.8 arm transport: the UMI gripper on PyBullet and Isaac (2026-12-23)

**Result: PyBullet 3/3 and Isaac 3/3.** The UMI gripper on the Franka FER picks the 40 mm, 100 g block off one post,
carries it 0.3 m to a second post, releases it and returns home, judged by simulator truth.

Implemented, experimental; no physical qualification. The robot is `asset_umi_fer`, identity `0aed869d`.

## What was built

- **The robot.** The [bench gripper](../r58-umi-urdf-2026-12-23/README.md) under the lab's FER adapter plate, with the
  same grasp, servos and Isaac joint armature. Installed by `scripts/provision_hand_arm.py umi --download`.
- **The fixture (`umi_fer_transport`).** Two posts 0.3 m apart. The pads close over the block's middle, so the hand
  lifts and lowers straight, without a side exit.

The arm, mount, planner, runner and checks are those of the
[Robotiq round](../r58-robotiq-arm-transport-2026-12-23/README.md).

## The round

| Run | Grasp shift (10 mm) | Rise (50 ± 10 mm) | Hold tilt (0.15 rad) | Carry error (15 mm) | Placed error (10 mm) | Release motion (5 mm) | Transport | Result |
|---|---|---|---|---|---|---|---|---|
| pybullet-1 | 0.0 mm | 49.9 mm | 0.0001 | 0.2 mm | 0.2 mm | 0.1 mm | 300.0 mm | pass |
| pybullet-2 | 0.0 mm | 49.9 mm | 0.0001 | 0.2 mm | 0.2 mm | 0.1 mm | 300.0 mm | pass |
| pybullet-3 | 0.0 mm | 49.9 mm | 0.0002 | 0.2 mm | 0.2 mm | 0.1 mm | 300.0 mm | pass |
| isaac-1 | 0.2 mm | 49.9 mm | 0.0009 | 0.4 mm | 0.8 mm | 0.4 mm | 300.5 mm | pass |
| isaac-2 | 0.3 mm | 49.9 mm | 0.0019 | 0.4 mm | 0.6 mm | 0.3 mm | 300.6 mm | pass |
| isaac-3 | 0.2 mm | 49.9 mm | 0.0007 | 0.4 mm | 0.8 mm | 0.5 mm | 300.6 mm | pass |

No articulation fault.

## From the GUI

`scripts/qualify_hand_transport_gui.py` opens the real window on a virtual display, selects the robot, its map and
Display, presses Run and then **Run transport** (`run_gui.sh`; reports in `results/gui-*.json`). One run each:

| Run | Result |
|---|---|
| PyBullet | pass: block moved 300 mm, set down 0.2 mm from its target |
| Isaac | pass: 300 mm, 0.9 mm |
| PyBullet, **Stop transport** during the carry | pass: the cycle ended and no joint moved afterwards (below 1e-9 rad) |

After each full cycle the panel refused a second run, as intended.

## Limits

- One block, one pair of posts, one speed. The judged cycle uses the simulator's block pose, not a camera.
- No contact force is recorded; the grip force follows from the declared slide servos.
- Neither backend simulates contact between the robot's own links. The planner checks the hand against the arm.
- MuJoCo has no run of this robot.

## Files

- `run_case.sh`, `run_round.sh`, `run_gui.sh`, `progress.txt`, `results/`.
- Run logs: `/workspace/molar/robot_lab_runtime/r58-umi-arm-transport-20261223/` and
  `/workspace/molar/robot_lab_runtime/r58-umi-gui-20261223/`.

Every build, test and cycle took the physics lock.
