# Go2 stops just after the start on the flat obstacle map

**Date:** January 1, 2027. **Status:** cause found, fix checked offline only; the
simulator round is queued.

## What was seen

In the [round of December 31](../v13-go2-gazebo-flat-2026-12-31/README.md) the Go2
often gave up its first goal about a second after it started to walk. The path
follower reported "collision ahead", and the recovery turn and back-up did not
help.

## Cause

On `nav_obstacle` the robot starts at (−7, −7) facing east. A block begins 0.3 m
ahead of it and 0.7 m to its left. For some goals the cheaper route leads north,
round the block. The Go2 then did not turn first: it walked at 0.4 m/s and turned
at the same time, a left arc of 0.5 m radius that runs into the block's corner.
The path follower looks one second ahead, sees the corner and stops.

The robot was told not to turn first (`use_rotate_to_heading: false`). That was
right on October 16, 2026: its walking policy of that time could not turn on the
spot on Isaac. The default policy since December 23, `go2_moe_cts`, can. The A1 and
the B2 already turn first.

## Offline check

[replay.py](replay.py) drives a point robot with the Go2's footprint over the map
with the same route, path follower and look-ahead ([output](replay.txt)). "Turn
first" means that the robot turns on the spot while the route is more than the given
angle off its heading.

| Drives | As it was | Turn first from 45° | from 30° | from 20° |
|---|---|---|---|---|
| First drive of the 18 recorded missions | 10 of 18 reach the goal | 18 | 18 | 18 |
| Random starts, headings and goals | 42 of 56 | 56 | 56 | 56 |
| Closest the body's centre came to an obstacle, random drives | 0.35 m | 0.36 m | 0.39 m | 0.41 m |

"As it was" gives the real result, stop or no stop, in all 18 recorded missions. 20°
leaves the most room, so the round uses it.

The check knows nothing about the gait, localization error or the time that a turn
takes.

## Round

[run_all.sh](run_all.sh) drives the goals in [cells.txt](cells.txt) before and after
[turn_first.patch](turn_first.patch): eight on Gazebo, three on MuJoCo and three on
Isaac. Gazebo 1–6 and MuJoCo 1–3 are the goals of the last half of the previous
round. Gazebo 7 and 8 are the two missions of its first half that got no stop test.
Isaac drives MuJoCo's goals. Rules, fixed before the round:

1. A mission passes if the mission script passes it, both goals are reached within
   0.25 m of truth and the cancelled drive stops in less than 1.0 s.
2. The setting stays only if more missions pass in total and no simulator passes
   fewer than before.
3. All runs count. If the robot does not turn on the spot at the start of a drive
   that leads north, the second half is invalid.

Generated hills and the policy `go2_himloco` use forward arcs and are not affected.

Results: pending.
