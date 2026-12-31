# YuMi finger pads on Isaac (December 31, 2026)

**Status: implemented, not measured in a simulator yet.** The round below is queued.

## What failed

In the earlier Isaac rounds the YuMi missed the 10 mm or 5 degree limit in five moves:

| Task | Before | Failed moves |
|---|---|---|
| [Offset part](../r57-compound-arms-2026-12-26/README.md) | 8 of 10 | 13.7 mm, 12.4 mm |
| [Arch](../r57-compound-arms-2026-12-26/README.md) | 8 of 10 | 11.9 mm, 5.8 degrees |
| [Cube with the camera](../r57-camera-arms-2026-12-26/README.md) | 19 of 20 | one move |
| [Cube](../r57-yumi-pick-place-2026-12-24/README.md) | 20 of 20 | none |

The recorded paths of the offset part and the arch show the same fault in every move, also in those
that passed: the part slid 8.5 to 11 mm down the fingers when the arm lifted it and turned 7 to
31 degrees while carried. No other gripper lets a part move more than 0.5 mm on Isaac.

## Likely cause

Isaac's physics engine keeps at most 64 corners of a convex shape. The convex shape of a YuMi
finger has 588, so the flat pad probably lost its edges and touched the part on a rounded surface.
This has not been measured directly. If the round shows the same sliding, the explanation is wrong.

## What changed

`isaac_box_collisions` in the robot's overlay names links that collide as the box around their
mesh, as `gazebo_box_collisions` already does for Gazebo. The YuMi's four fingers use it (boxes of
10.9 x 21.2 x 52.2 mm). Only the copy that Isaac imports is changed; the source model is not.

## Round

[run_all.sh](run_all.sh) builds the change and repeats the four tasks with the seed of the first
rounds. The limits were fixed before any result: every placement at most 10 mm and 5 degrees off,
10 of 10 moves for the cube, offset part and arch, and 20 of 20 for the camera task.

The cube is repeated because its contacts change too. The older results stay recorded.
