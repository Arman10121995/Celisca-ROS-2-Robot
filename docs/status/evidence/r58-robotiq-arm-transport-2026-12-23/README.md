# R5.8 arm transport: the Robotiq 2F-85 on PyBullet and Isaac (2026-12-23)

**Result: Isaac 3/3 and PyBullet 3/3.** The Robotiq 2F-85 on the Franka FER picks the 40 mm, 100 g
block off one post, carries it 0.3 m to a second post, releases it and returns home, judged by simulator truth.

Implemented, experimental; no physical qualification. The robot is `asset_robotiq_fer`, identity `9e6bc4a1`.

## What was built

- **The robot.** The [bench gripper](../r58-robotiq-urdf-2026-12-23/README.md) under the lab's FER adapter plate, with
  the same grasp, servo, couplings and Isaac joint armature. Installed by
  `scripts/provision_hand_arm.py robotiq --download`.
- **Couplings in the planner.** `hand_transport` now moves the five linkage joints with the knuckle when it checks the
  hand against the posts and the arm. Before, it knew only hands whose joints are all driven.
- **The fixture (`robotiq_fer_transport`).** Two 30 mm posts 0.3 m apart. The pads close over the block's middle and
  stay above its lower edge, so the hand lifts and lowers straight, without a side exit.

The arm, mount, planner and checks are those of the [December 21 round](../r58-arm-transport-2026-12-21/README.md), on
the runner that [keeps its heartbeat while it plans](../r58-allegro-arm-transport-2026-12-23/README.md#the-runner-dropped-the-block).

## The round

| Run | Grasp shift (10 mm) | Rise (50 ± 10 mm) | Hold tilt (0.15 rad) | Carry error (15 mm) | Placed error (10 mm) | Release motion (5 mm) | Transport | Result |
|---|---|---|---|---|---|---|---|---|
| isaac-1 | 0.8 mm | 50.1 mm | 0.005 | 0.4 mm | 0.5 mm | 0.6 mm | 299.9 mm | pass |
| isaac-2 | 1.0 mm | 50.1 mm | 0.004 | 0.4 mm | 0.3 mm | 0.9 mm | 301.2 mm | pass |
| isaac-3 | 0.5 mm | 50.1 mm | 0.005 | 0.4 mm | 0.4 mm | 0.5 mm | 299.9 mm | pass |
| pybullet-1 | 0.5 mm | 48.8 mm | 0.012 | 0.2 mm | 0.4 mm | 0.2 mm | 299.9 mm | pass |
| pybullet-2 | 0.5 mm | 48.8 mm | 0.012 | 0.2 mm | 0.4 mm | 0.3 mm | 299.9 mm | pass |
| pybullet-3 | 0.5 mm | 48.8 mm | 0.012 | 0.2 mm | 0.4 mm | 0.4 mm | 299.9 mm | pass |

No articulation fault.

## From the GUI

`scripts/qualify_hand_transport_gui.py` opens the real window on a virtual display, selects the robot, its map and
Display, presses Run and then **Run transport** (`run_gui.sh`; reports in `results/gui-*.json`). One run each:

| Run | Result |
|---|---|
| PyBullet | pass: block moved 300 mm, set down 0.4 mm from its target |
| Isaac | pass: 300 mm, 0.6 mm |
| PyBullet, **Stop transport** during the carry | pass: the cycle ended and no joint moved afterwards (below 1e-9 rad) |

After each full cycle the panel refused a second run, as intended.

## Limits

- One block, one pair of posts, one speed. The judged cycle uses the simulator's block pose, not a camera.
- No contact force is recorded; the grip force follows from the declared 2 N·m knuckle effort.
- Neither backend simulates contact between the robot's own links. The planner checks the hand against the arm.
- MuJoCo has no run of this robot.

## Files

- `run_case.sh`, `run_gui.sh`, `progress.txt`, `results/`.
- Run logs: `/workspace/molar/robot_lab_runtime/r58-robotiq-arm-transport-20261223/` and
  `/workspace/molar/robot_lab_runtime/r58-robotiq-gui-20261223/`.

Every build, test and cycle took the physics lock.
