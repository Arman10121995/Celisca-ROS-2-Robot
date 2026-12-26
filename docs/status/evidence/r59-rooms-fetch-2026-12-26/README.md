# Fetch through a doorway (R5.9)

One of 15 rounds is done and passed; the rest is queued. Implemented,
experimental.

`mobile_fetch_lab_rooms` has two rooms joined by a 1.0 m doorway. The object
table is in one room and the drop table in the other. Nav2 must therefore carry
the block through a door.

| Robot | Simulators | Rounds each |
|---|---|---:|
| Hello Robot Stretch 3 | PyBullet, Isaac | 3 |
| PAL TIAGo | MuJoCo, PyBullet, Isaac | 3 |

A round passes when all of these hold:

- the pick-place node reports the block placed on the drop table, judged by
  simulator truth,
- the gripper withdraws from the block,
- the robot refuses arm commands while it drives, and the base stays still
  while the arm moves.

The head camera locates the block for the grasp. On Stretch 3 the wrist camera
also measures how the gripper holds it before placing. The table approach pose, including
where the block lies, still comes from simulator truth.

## Results so far

| Case | Round | Result | Camera error at the pick | Time |
|---|---:|---|---:|---:|
| Stretch 3, PyBullet | 1 | passed | 1 mm | 169 s |

## Reproduce

`run_all.sh [stretch3-pybullet-1 tiago-mujoco-2 ...]` runs the rounds under the
physics lock.
