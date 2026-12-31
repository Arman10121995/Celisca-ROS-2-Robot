# Grip friction against twisting on PyBullet (December 31, 2026)

**Status: 2 of 5 tasks passed on December 31, so the 2F-140 on PyBullet is still experimental.**
The off-centre part is fixed, but the box got worse. The results and the next step are at the end.

## What failed

On PyBullet the FER with the Robotiq 2F-140 passed the cube repeat (10 of 10) and missed the
others: box 9 of 10, arch 9 of 10, offset part 5 of 10, camera 14 of 16 before it stopped. Parts
turned in the hand while the arm carried them. PyBullet, like Gazebo, has no friction against
twisting unless a link asks for it.

## What changed

`pybullet_grip_pads` in the robot's overlay names the two pad links and a torsional friction
length (5 mm, the value the Gazebo grippers use). Only the 2F-140 uses it.

## Hand-only check

[grip_probe.py](grip_probe.py) holds a cube, a box and the offset part between the pads and shakes
them sideways ([output](grip-probe.txt)). Four cases without the friction turned by more than
5 degrees. The worst turned by 90 degrees, and one of them dropped the box. With the friction the
worst case turned by 4.6 degrees. Those were parts gripped 6 degrees askew that settled flat
against the pads.

## Round

[run_all.sh](run_all.sh) builds the change and repeats the five tasks with the seed of the first
rounds. The limits were fixed before any result: every placement at most 10 mm and 5 degrees off,
10 of 10 moves for the cube, box, offset part and arch, and 20 of 20 for the camera task.
The older results stay recorded.

## Results

One run of each task with seed 1. The receipts are in [results](results).

| Task | Before | Now | Largest error | Verdict |
|---|---|---|---|---|
| Cube | 10 of 10 | 10 of 10 | 1.5 mm, 0.3° | pass |
| Off-centre part | 5 of 10 | 10 of 10 | 7.2 mm, 2.1° | pass |
| Arch | 9 of 10 | 9 of 10 | 15.0 mm, 1.5° | fail |
| Box | 9 of 10 | 6 of 10 | 31.3 mm, 5.1° | fail |
| Camera, cube | 14 of 16, stopped early | 19 of 20 | 31.6 mm in the failed move | fail |

## Why parts still tilt

The pads do not stay parallel. In every box and arch carry the two coupled inner finger joints open
0.02 to 0.08 rad further than the joint they should follow. The pads then lean outward by 2.6 to
4.3 degrees around the box and by 1.4 to 3.4 degrees around the arch. Around the 100 mm box the gap
is about 98 mm at the top of the pads and 106 to 107 mm at the tips. Only the top edge of the box is
held, so it can swing there and drop flat beside its target. [pad_tilt.py](pad_tilt.py) computes
this from the finger angles in the receipts.

The same lean is in the PyBullet rounds from before this change, so the new friction did not cause
it. On MuJoCo, Gazebo and Isaac the pads stay parallel within 0.15 degrees. Why the box does worse
with the friction than without it is not explained; each round is a single seed.

The hand-only check above missed this because it held a 40 mm, 50 g box and drove only one joint.

## What closes the gap

[coupling_probe.py](coupling_probe.py) holds the real 100 mm, 200 g box and the cube in the hand
alone, with the arm's own finger motors, and sways them at 0.2 g
([output](coupling-probe.txt)). It reproduces the lean: 2 degrees per pad, with only the top edge
touching. The lean and grip force below are for the box.

| Setting | Lean, left and right | Grip force | Contact |
|---|---|---|---|
| As in the round, 50 solver iterations | 1.95°, 2.05° | 13 N | top edge |
| Follower motors held to the driving joint's force limit | 1.95°, 2.05° | 13 N | top edge |
| 200 iterations | 1.49°, 1.87° | 52 N | top edge |
| **1000 iterations** | **0.75°, 0.85°** | **160 N** | **both edges** |
| 960 Hz physics, 50 iterations | 0.76°, 0.95° | 101 N | both edges |

- **The solver stops too early.** Bullet's default 50 iterations do not bring the coupled finger
  joints and the contacts into agreement. More iterations or smaller steps more than halve the lean and
  grip the box along its whole height.
- **The follower motors are not the cause.** Limiting them changed nothing.
- **Softer couplings are worse.** At 0.1 instead of 0.9 the box fell out.
- Without the pad friction the box turned by 59 degrees, so the friction stays.

## Next

[solver_iterations.patch](solver_iterations.patch) sets 1000 iterations for this arm only.
[run_solver.sh](run_solver.sh), queued, repeats all five tasks with seeds 1 and 2 and checks the
count in the simulator's own log. Rules, fixed before any result:

1. The limits stay: 10 mm and 5 degrees, 10 of 10 moves, 20 of 20 with the camera.
2. The setting stays only if box and arch together place more than the 15 of 20 above with seed 1
   and the cube and the off-centre part still pass with seed 1.
3. A task counts as solved only if both seeds pass.
4. Every run counts.
