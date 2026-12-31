# Repairs for the failed Panda and 2F-140 rounds (December 31, 2026)

**Status: all 12 cases of the round passed on December 31.** The results are at the end.

## What failed and why

**Panda, camera grasps** ([round](../r57-camera-arms-2026-12-26/README.md)). Three of four
simulators stopped at 4 of 5 moves. The arm went straight from a placement to Home, and the
straight joint path led through the cube it had just placed. The cube moved 12.8 mm.

**Panda, one camera over both tables** ([round](../r57-place-camera-2026-12-26/README.md)).
All four simulators stopped at 18 of 19 moves. The planner chose a grasp first and looked for a
way to place the cube afterwards. The requested turn of -0.73 rad was beyond the wrist with that
grasp, so the plan failed, although another grasp could have done it.

**2F-140 on Gazebo** (cube 8 of 10, box dropped at the first try, camera 14 of 20). Gazebo's physics engine has no
friction against twisting. A part held off its centre swung about the line between the pads, the
cube by up to 52 degrees. `gazebo_grip_torsion` corrects this, but only worked for grippers with
two sliding fingers. The Robotiq fingers turn.

## What changed

- A pick-and-place request may contain `"return_home": true` (fixed arms). The arm then plans its
  way Home around the placed object, and the object may move at most 5 mm. The camera check sends
  it with every move. The GUI has the option **Return Home afterwards**.
- A grasp from which the object cannot be placed is dropped, and the planner tries the next one.
- `gazebo_grip_pads` names the two pad links and the closing axis of a gripper with turning
  fingers. The friction is computed from the smallest pad force the finger motor can hold over the
  whole stroke, 17.5 N for the 2F-85 and 20.0 N for the 2F-140.

Offline, the recorded Panda moves that failed now have a plan, and 20 planned moves each for the
Panda (seeds 1 and 2), the 2F-85 and the YuMi (seed 1) had no planning failure.

## Round

[run_all.sh](run_all.sh) builds the changes, adds [overlay.patch](overlay.patch) to the two
Robotiq profiles and runs 12 cases. The limits are those of the first rounds and were fixed
before any result:

| Case | Simulators | Pass |
|---|---|---|
| 2F-140, cube and box | Gazebo | 10 of 10 moves, each at most 10 mm and 5 degrees off |
| 2F-140 and 2F-85, camera | Gazebo | 20 of 20, same limits |
| Panda, camera | all four | 20 of 20, same limits |
| Panda, camera over both tables | all four | 20 of 20, same limits |

The 2F-85 passed before. It is repeated because its contact friction changes too. A case that
fails stays recorded, and the older results are not replaced.

## Results

Every case passed its first and only run. The receipts are in [results](results).

| Case | Simulator | Before | Now | Largest error |
|---|---|---|---|---|
| 2F-140, cube | Gazebo | 8 of 10 | 10 of 10 | 0.3 mm, 0.0° |
| 2F-140, box | Gazebo | 0 of 1 | 10 of 10 | 0.8 mm, 0.1° |
| 2F-140, camera | Gazebo | 14 of 20 | 20 of 20 | 0.9 mm, 0.0° |
| 2F-85, camera | Gazebo | passed | 20 of 20 | 2.2 mm, 0.0° |
| Panda, camera | MuJoCo | see below | 20 of 20 | 1.2 mm, 1.2° |
| Panda, camera | PyBullet | see below | 20 of 20 | 2.1 mm, 1.5° |
| Panda, camera | Gazebo | see below | 20 of 20 | 1.0 mm, 1.3° |
| Panda, camera | Isaac | see below | 20 of 20 | 1.3 mm, 3.9° |
| Panda, both tables | MuJoCo | 18 of 19 | 20 of 20 | 1.2 mm, 1.2° |
| Panda, both tables | PyBullet | 18 of 19 | 20 of 20 | 2.1 mm, 2.6° |
| Panda, both tables | Gazebo | 18 of 19 | 20 of 20 | 1.3 mm, 1.2° |
| Panda, both tables | Isaac | 18 of 19 | 20 of 20 | 0.9 mm, 1.9° |

In the first Panda camera round three of the four simulators stopped at 4 of 5 moves.

With the newest run of every case, 18 of the 20 camera rounds pass. The other two are the 2F-140
on PyBullet and the YuMi on Isaac, whose repeats are separate
([2F-140](../r57-pybullet-torsion-2026-12-31/README.md), [YuMi](../r57-yumi-isaac-2026-12-31/README.md)).
All 12 rounds with one camera over both tables pass.

Each case is one random seed of 10 or 20 moves with a cube or a box. In the *camera* cases the
way back uses simulator truth; in the *both tables* cases every move uses the camera.
