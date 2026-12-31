# R2 upper bodies, R2 gripper and PR2 arms on lab servos (R3.6)

**State on December 31, 2026: all 15 screens pass.** In the first round
(December 27) 4 of 15 passed. The causes were corrected, and the 11 failed
screens passed when repeated on December 28.

The five imported models came without a controller. The lab adds position
servos sized from each joint's own effort limit.

| Profile | Moving part |
|---|---|
| `asset_r2_description_r2c_sim_upperbody_dynamics` | R2C upper body |
| `asset_r2_description_r2b_sim_upperbody_dynamics` | R2B upper body |
| `asset_r2_description_r2c5_dynamics` | R2C5 upper body |
| `asset_r2_description_r2_left_gripper` | R2 foot gripper |
| `asset_pr2` | PR2 arms, head and torso |

- Simulators: MuJoCo, PyBullet and Isaac, 15 screens, one run each.
- Each position joint moves 0.5 rad and back. It passes when it settles within
  0.03 rad in 60 s and then stays within 0.06 rad for a second.
- Joints without a range get a velocity command both ways and must then hold.
- Stop during a long move must hold the joint. So must a lost operator
  heartbeat.
- A screen passes when every check does.

PR2's shoulders lift at most 30 N·m, less than the outstretched arm needs. Its
home pose is therefore folded.

## First round

| Profile | MuJoCo | PyBullet | Isaac |
|---|---|---|---|
| R2C upper body | failed (1) | passed | failed (4) |
| R2B upper body | failed (1) | passed | failed (4) |
| R2C5 upper body | failed (1) | passed | failed (4) |
| R2 foot gripper | failed (3) | failed (3) | failed (4) |
| PR2 | failed (2) | passed | failed (5) |

1. **The R2's neck stops at 0.25 rad.** NASA's description lets the lower neck
   joint turn ±1.22 rad, but its own collision meshes of neck and chest meet at
   0.25 rad. MuJoCo now ignores that one pair. PyBullet and Isaac run without
   it as well, so on all three the neck can pass through the chest mesh.
2. **The PR2's torso was pushed out of its range.** The fixed base is one
   convex shape on MuJoCo. The torso, both shoulders and the casters lie up to
   0.32 m inside it. MuJoCo now ignores contacts between these links and the
   base. The arms can still hit the base.
3. **The gripper's range was too short for the lost-heartbeat check.** All
   other checks passed and the joint held still. The check wants the held joint
   to be more than 0.3 rad from its target, and only 0.18 and 0.25 rad were
   left. The script now starts such a joint at the other end of its range. The
   limit is unchanged.
4. **Isaac did not find the R2's joints.** Their names contain slashes
   (`r2/left_arm/joint0`), which Isaac's scene format does not allow. The
   Isaac bridge now translates such names in both directions.
5. **The PR2's left forearm roll creeps on Isaac.** After a stop it still
   turned at 0.0101 rad/s; the limit is 0.01. The servo had been softened for
   MuJoCo. Isaac now gets the original stiffness, with which the driven PR2's
   first round crept at most 0.0008 rad/s.

## Second round

The 11 failed screens ran once more on December 28 with the same criteria.
**All 11 passed** ([reports](results-second/)). The limit for the final position
is 0.03 rad.

| Profile | Simulators repeated | Largest final position error (rad) |
|---|---|---|
| R2C upper body | MuJoCo, Isaac | 0.017 (Isaac) |
| R2B upper body | MuJoCo, Isaac | 0.018 (Isaac) |
| R2C5 upper body | MuJoCo, Isaac | 0.017 (Isaac) |
| R2 foot gripper | MuJoCo, PyBullet, Isaac | 0.000 |
| PR2 | MuJoCo, Isaac | 0.008 (Isaac) |

The four PyBullet screens that passed in the first round were not repeated.

One detail of the screen changed on 2026-12-27, before this round. A joint that
starts close to its upper limit now moves down first, so it makes a real move.
In the first round the PR2's two shoulder lift joints passed on Isaac after a
test move of 4 mrad. I checked 66 stored report files, some of them copies, for
such tiny or incomplete moves. Three reports contain one, and all three had
failed anyway for other reasons.

## Notes on the setup

Before the first round ran, PR2's forearm and wrist rolls got a softer speed servo
and, on MuJoCo, rotor inertia. The driven PR2 had shown that they stand still
with the first setting ([why](../r36-pr2-drive-2026-12-26/README.md#first-round)).

These screens show that the joints follow commands. They do not test a task.

## Reproduce

`run_screens.sh [mujoco pybullet isaac]` runs the screens under the physics
lock; `ROBOTS="asset_pr2"` selects profiles. Output goes to
`/workspace/molar/robot_lab_runtime/r36-lab-servos-20261226`; a copy of the
first round is in [`results/`](results/). `run_repeat.sh` builds the MuJoCo and
Isaac packages and runs the second round.
