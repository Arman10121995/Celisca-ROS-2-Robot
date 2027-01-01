# Go2 stops just after the start on the flat obstacle map

**Date:** January 1, 2027. **Status:** the robot now turns first. 11 of 14
missions pass, 9 before.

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

## Results

January 1, 2027. All 28 missions ran ([reports](reports/)). Passed missions:

| Simulator | Missions | Before | After |
|---|---|---|---|
| Gazebo | 8 | 3 | 5 |
| MuJoCo | 3 | 3 | 3 |
| Isaac | 3 | 3 | 3 |
| **Total** | **14** | **9** | **11** |

By rule 2 the setting stays.

- **The cause is gone.** No drive was aborted after the change; three were before. "Collision ahead" fell from
  160 log lines to 22 over the eight Gazebo missions.
- **Gained:** Gazebo 2, 5 and 8. **Lost:** Gazebo 4, whose second goal was missed by 0.28 m instead of 0.21 m.
- **Still failing:** Gazebo 1, 4 and 7. All three end 0.28 to 0.30 m from the second goal; the limit is 0.25 m. By its
  own estimate the robot is then 0.14 to 0.15 m from the goal. It stops as soon as it enters its goal tolerance, and the
  localization error adds the rest. A robot that walks on to its closest approach, as
  [on the hills](../r12-goal-arrival-2027-01-01/README.md), would have more room here too. That is not tried yet.
- **The second half is valid (rule 3).** The robot turned on the spot during the whole first second in 11 of 14
  missions. In the other three (Gazebo 3 and 6, MuJoCo 3) it walked off at once. Before, it turned on the spot for at
  most 9 % of that second.

The two halves ran at different commits. The Go2's flat missions use none of the files that changed between them,
except the setting itself.

