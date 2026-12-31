# YuMi finger pads on Isaac (December 31, 2026)

**Status: 3 of 4 tasks passed.** The cube, the offset part and the arch were placed 10 of 10 times.
The camera task placed 19 of 20, because of the camera's heading estimate and not the grip.

## Results

| Task | Before | Now | Largest error now |
|---|---|---|---|
| Cube | 20 of 20 | 10 of 10 | 1.4 mm, 0.1 degrees |
| Offset part | 8 of 10 | 10 of 10 | 4.5 mm, 2.3 degrees |
| Arch | 8 of 10 | 10 of 10 | 6.3 mm, 2.6 degrees |
| Cube with the camera | 19 of 20 | **19 of 20** | one move turned by 6.2 degrees |

The sliding is smaller but not gone. While the arm lifted a part, it slid down the fingers by:

| Part | Before | Now |
|---|---|---|
| Offset part | 8.1 to 13.3 mm | 0.6 to 6.3 mm |
| Arch | 8.5 to 10.4 mm | 2.7 to 4.6 mm |
| Cube | not compared | at most 0.1 mm |

So the rounded pads explain only a part of the sliding. The rest is still open.

In the failed camera move the cube was turned by 9.2 degrees and the camera reported 0.0. It was
put down 0.3 mm from its target, but turned too far. The move that failed in the first round had
the same cause. The [heading fix](../r57-camera-heading-2026-12-31/README.md) has its own round.

## What failed

In the earlier Isaac rounds the YuMi missed the 10 mm or 5 degree limit in five moves:

| Task | Before | Failed moves |
|---|---|---|
| [Offset part](../r57-compound-arms-2026-12-26/README.md) | 8 of 10 | 13.7 mm, 12.4 mm |
| [Arch](../r57-compound-arms-2026-12-26/README.md) | 8 of 10 | 11.9 mm, 5.8 degrees |
| [Cube with the camera](../r57-camera-arms-2026-12-26/README.md) | 19 of 20 | one move |
| [Cube](../r57-yumi-pick-place-2026-12-24/README.md) | 20 of 20 | none |

The recorded paths of the offset part and the arch show the same fault in every move, also in those
that passed: the part slid 8.1 to 13.3 mm down the fingers when the arm lifted it.
No other gripper lets a part move more than 0.5 mm on Isaac.

An earlier version of this page also said that the part turned 7 to 31 degrees while carried. Most
of that was the arm tilting its hand by 7 to 25 degrees on the way. In the hand itself the offset
part turned 3 to 14 degrees and the arch 3 to 10; now it is 3 to 5 and 1 to 7.

## Likely cause

Isaac's physics engine keeps at most 64 corners of a convex shape. The convex shape of a YuMi
finger has 588, so the flat pad probably lost its edges and touched the part on a rounded surface.
This has not been measured directly.

## What changed

`isaac_box_collisions` in the robot's overlay names links that collide as the box around their
mesh, as `gazebo_box_collisions` already does for Gazebo. The YuMi's four fingers use it (boxes of
10.9 x 21.2 x 52.2 mm). Only the copy that Isaac imports is changed; the source model is not.

## Round

[run_all.sh](run_all.sh) builds the change and repeats the four tasks with the seed of the first
rounds. The limits were fixed before any result: every placement at most 10 mm and 5 degrees off,
10 of 10 moves for the cube, offset part and arch, and 20 of 20 for the camera task.

The cube is repeated because its contacts change too. The older results stay recorded.
