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

## Next

[coupling_probe.py](coupling_probe.py) holds the real 100 mm, 200 g box with the arm's own finger
motors and tries stiffer couplings and finer solver settings. It is queued. The friction stays in
the overlay until that is settled, because it fixed the off-centre part.
