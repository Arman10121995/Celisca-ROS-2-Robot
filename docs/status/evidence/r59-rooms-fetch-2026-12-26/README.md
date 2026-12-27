# Fetch through a doorway (R5.9)

Four of 15 rounds passed (December 27, 2026). Stretch 3 carried the block
through the door in 4 of 6 rounds. TIAGo never started the carry, 0 of 9.
Both causes are known. The fixes are in code and the
[next round](../r59-rooms-rpp-2026-12-27/README.md) is queued.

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

## Results

| Robot, simulator | Passed | Camera error at the pick | Time per passed round |
|---|---:|---:|---:|
| Stretch 3, PyBullet | 2 of 3 | 1.0 to 1.1 mm | 169 to 188 s |
| Stretch 3, Isaac | 2 of 3 | 1.4 to 1.8 mm | 243 to 325 s |
| TIAGo, MuJoCo | 0 of 3 | 0.7 to 1.8 mm | |
| TIAGo, PyBullet | 0 of 3 | 3.5 to 3.7 mm | |
| TIAGo, Isaac | 0 of 3 | 2.2 to 3.5 mm | |

The grasp worked in all 15 rounds.

### TIAGo: the second room is too small for its turn

All nine rounds end with the same message: `carry not planned: cannot turn at
(0.45, 2.83): partition_east 0.68 m away`. With the block in its hand TIAGo
needs 0.85 m around it to turn. It would have to turn 0.68 m from the wall
between the rooms. The refusal is correct, and the room is at fault. The drop
table has to stand further from that wall.

### Stretch 3: Nav2 stops in front of the door

Round 2 failed on both simulators, at almost the same place: (0.12, 1.46) on
PyBullet and (0.04, 1.45) on Isaac. The robot stood still in front of the
doorway until Nav2 gave up.

The local planner (DWB) scores a motion partly by its distance to the end of
the visible path. That distance ignores walls. Behind the door the path turns
right, so the goal lies on the other side of the wall, and any motion towards
the door scores worse than standing still.

I rebuilt these scoring rules in [dwbdoor.py](dwbdoor.py) and ran them on this
map from seven starting poses. With the present settings the robot stops in six of
seven, at the same place as in the simulators. None of the ten other settings
arrives from all seven; the best, a longer look-ahead of 3 s, arrives from
five. The next round therefore uses a path-following controller, Regulated
Pure Pursuit, for Stretch 3.

## Limits

- These rounds ran with a version of `urdf_pick_place.py` that was not
  committed yet. It also stops when the block reaches further from the base
  than planned. No round ended for that reason.
- The map is the one at commit a5155436. After this round the drop table was
  moved 0.4 m further from the wall between the rooms. By calculation TIAGo then
  turns 1.07 m from the nearest obstacle. No round has run on the new map yet.

## Reproduce

`run_all.sh [stretch3-pybullet-1 tiago-mujoco-2 ...]` runs the rounds under the
physics lock.
