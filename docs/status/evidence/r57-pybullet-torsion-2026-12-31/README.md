# Grip friction against twisting on PyBullet (December 31, 2026)

**Status: implemented and checked with the hand alone. The arm rounds are queued.**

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
