# R5.8 arm transport: the Shadow Hand carried by a UR10e (2026-12-23)

**Result: Isaac 7/7 and PyBullet 3/3 on the final runner.** The bench Shadow Hand rides on a Universal Robots UR10e,
which picks the 30 mm, 100 g bench block off one post, carries it 0.3 m to a second post, releases it and returns
home, judged by simulator truth. This is the first bench hand carried on both URDF backends together with the
[LEAP](../r58-leap-arm-transport-2026-12-23/README.md).

One earlier Isaac cycle failed: the runner sampled and released while the arm still swung. That fault is
[described below](#the-arm-was-sampled-while-it-still-swung); the runner was fixed and every arm transport repeated.
The release margin on Isaac stays thin: 3.9-4.7 mm of block motion against the 5 mm limit.

Implemented, experimental; no physical qualification. The provisioned robot is `asset_shadow_ur10e`, identity
`d2e72c51`, 37.674 kg.

## What was built

- **The arm, from Universal Robots' own data.** `robot_lab_utils/ur10e.py` writes the UR10e URDF from the pinned
  `ur_description` (BSD-3-Clause, new catalog source): kinematics, limits, inertials and meshes, read as data. The
  xacro is not executed. The Shadow weighs 4.67 kg, above the FER's 3 kg payload; the UR10e carries 12.5 kg.
- **The mount.** `hand_arm.ARMS` now holds the FER and the UR10e, and a bench module may name its `ARM`. The Shadow
  hangs under the same level 10 mm lab adapter plate, on the back of its forearm. The bench grasps are unchanged
  (`shadow_bench.grasp_stages`: PyBullet and Isaac have their own).
- **Spawn at home.** At zero the UR10e lies stretched out 0.18 m above the floor. The first cycle on each backend
  (`try-*-1`) never got home because a post caught the Shadow's thumb. The contract now sets the existing
  `spawn_at_home` key for this arm.
- **Collision meshes.** The MuJoCo planning model staged meshes by file name, so a visual mesh replaced a collision
  mesh of the same name (12 links of this robot). `mujoco_spawner._stage_meshes` keeps them apart
  (`test_mesh_staging.py`).
- **The fixture.** `shadow_ur10e_transport`: two posts at (0.85, -0.15) and (0.85, 0.15).
- **Provisioning.** `scripts/provision_hand_arm.py shadow`.

The planner and the checks are those of the [December 21 round](../r58-arm-transport-2026-12-21/README.md#checks).

## The round on the final runner (`run_rest_round.sh`)

| Run | Grasp shift (10 mm) | Rise (50 +- 10 mm) | Hold motion (10 mm) | Hold tilt (0.15) | Carry error (15 mm) | Placed error (10 mm) | Release motion (5 mm) | Transport | Result |
|---|---|---|---|---|---|---|---|---|---|
| rest-try-isaac-1 | 0.2 mm | 50.2 mm | 0.1 mm | 0.030 rad | 0.5 mm | 2.5 mm | 3.9 mm | 0.302 m | pass |
| rest-isaac-1 | 0.4 mm | 50.1 mm | 0.0 mm | 0.029 rad | 0.5 mm | 2.0 mm | 4.1 mm | 0.303 m | pass |
| rest-isaac-2 | 0.3 mm | 49.9 mm | 0.0 mm | 0.030 rad | 0.4 mm | 3.6 mm | 4.7 mm | 0.302 m | pass |
| rest-isaac-3 | 0.3 mm | 50.1 mm | 0.0 mm | 0.029 rad | 0.4 mm | 3.1 mm | 4.4 mm | 0.303 m | pass |
| rest-isaac-4 | 0.4 mm | 50.3 mm | 0.1 mm | 0.031 rad | 0.6 mm | 3.4 mm | 4.5 mm | 0.302 m | pass |
| rest-isaac-5 | 0.4 mm | 50.1 mm | 0.0 mm | 0.028 rad | 0.4 mm | 2.8 mm | 4.2 mm | 0.303 m | pass |
| rest-isaac-6 | 0.3 mm | 49.5 mm | 0.0 mm | 0.044 rad | 0.6 mm | 1.8 mm | 4.1 mm | 0.302 m | pass |
| rest-pybullet-1 | 1.7 mm | 50.0 mm | 0.0 mm | 0.045 rad | 0.1 mm | 0.4 mm | 3.6 mm | 0.304 m | pass |
| rest-pybullet-2 | 1.7 mm | 50.0 mm | 0.0 mm | 0.053 rad | 0.1 mm | 0.5 mm | 3.6 mm | 0.304 m | pass |
| rest-pybullet-3 | 1.8 mm | 50.0 mm | 0.0 mm | 0.050 rad | 0.1 mm | 0.5 mm | 3.6 mm | 0.304 m | pass |

No articulation fault; home within 0.1 mrad; no set-down offset was needed.

- **The release is the weak step.** Opening the tripod moves the block 3.6-4.7 mm and turns it about the vertical by
  0.16-0.21 rad on Isaac and 0.44-0.45 rad on PyBullet. The turn is not part of any check.
- **Isaac lowers the block 1.8-3.6 mm too high** (check: 5 mm), so it drops that far when the hand opens. The cause was
  not looked into.

## Recheck with the heartbeat kept during planning

The runner used to go silent while it planned, so the watchdog held the fingers at their measured angles
([Allegro round](../r58-allegro-arm-transport-2026-12-23/README.md#the-runner-dropped-the-block)). One run per backend on
the fixed runner:

| Run | Grasp shift | Rise | Hold tilt | Carry error | Placed error | Release motion | Result |
|---|---|---|---|---|---|---|---|
| heartbeat-isaac-1 | 0.5 mm | 50.3 mm | 0.032 rad | 0.6 mm | 1.5 mm | 3.9 mm | pass |
| heartbeat-pybullet-1 | 1.4 mm | 50.1 mm | 0.059 rad | 0.1 mm | 0.5 mm | 4.1 mm | pass |

## The arm was sampled while it still swung

The first round ran on a runner that took the arm for settled at the first sample within 3 mrad of its target:

| Runs | Rise | Hold motion (10 mm) | Placed height off (5 mm) | Release motion (5 mm) | Result |
|---|---|---|---|---|---|
| isaac-1 to -3 | 45.2, 47.7, 48.1 mm | 9.4, 3.5, 2.4 mm | 1.9, 3.2, 0.2 mm | 4.2, 4.4, 3.1 mm | 3/3 |
| hold-trace/trace-1 (Isaac) | 54.3 mm | 4.8 mm | **5.3 mm** | **6.5 mm** | **fail: placed, release** |
| pybullet-1 to -3 | 49.9-50.2 mm | 0.1-0.2 mm | 0.4-0.7 mm | 3.5-4.1 mm | 3/3 |

A hold motion of 9.4 mm against a 10 mm limit was the only warning in a 3/3 round. An instrumented cycle
(`hold-trace/cycle_trace.py`) then recorded the block through the hold: its height swung 286.0, 281.7, 282.2,
281.4 mm and stood still at 281.8 mm from about 0.6 s on. The block did not slip. The arm was still swinging through
its target, so each sample caught another phase of the swing, and in this cycle the hand also opened on a moving arm.

The runner now waits after every arm stage until no arm joint moves more than 1 mrad over 0.5 s of simulated time
(`rest`, at most 5 s), and reports the wait and the remaining spread. The limits did not change. The wait takes
0.6-1.0 s per stage; the Isaac hold motion fell to at most 0.1 mm and the rise to 49.5-50.3 mm. The passing arm
transports of December 21 and 23 used the old runner and were repeated on the new one (the Allegro's failed Isaac
set-down of December 21 was not): this hand, the
[LEAP](../r58-leap-arm-transport-2026-12-23/README.md) and the
[Allegro on PyBullet](../r58-hand-source-mass-2026-12-23/README.md).

## Files

- `run_case.sh` (one cycle), `run_round.sh` (the first round, old runner), `run_rest_round.sh` (the repeat of all arm
  transports). `results/round-sources.sha256` and `results/rest-round-sources.sha256` identify the sources of each.
- `results/try-*`: development cycles; `results/{pybullet,isaac}-*`: first round; `results/rest-*`: final runner.
  `progress.txt` lists every cycle with its robot identity.
- `hold-trace/`: the old runner, the instrumented copy and its cycle.
- Run logs: `/workspace/molar/robot_lab_runtime/r58-shadow-arm-transport-20261223/`.

## Host note

Every build, test, check and cycle took the physics lock.
