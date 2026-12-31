# Repairs for the failed Panda and 2F-140 rounds (December 31, 2026)

**Status: implemented, not measured in a simulator yet.** The round below is queued.

## What failed and why

**Panda, camera grasps** ([round](../r57-camera-arms-2026-12-26/README.md)). Three of four
simulators stopped at 4 of 5 moves. The arm went straight from a placement to Home, and the
straight joint path led through the cube it had just placed. The cube moved 12.8 mm.

**Panda, one camera over both tables** ([round](../r57-place-camera-2026-12-26/README.md)).
All four simulators stopped at 18 of 19 moves. The planner chose a grasp first and looked for a
way to place the cube afterwards. The requested turn of -0.73 rad was beyond the wrist with that
grasp, so the plan failed, although another grasp could have done it.

**2F-140 on Gazebo** (cube 8 of 10, box 0 of 10, camera 14 of 20). Gazebo's physics engine has no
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
