# V4: legged navigation on generated terrain, repeated on a corrected map (December 25, 2026)

**Status: implemented, experimental. The navigation map of every generated terrain was mirrored north–south until
this round; it is now correct. On the corrected 25° map the Go2 passes 28/32 missions to eight tight goal pairs
(11/16 before the last planner fix) and 6/6 at goals of its own. The A1 and G1 stall on that map's steep slopes and need
the 15° one: G1 5/6, A1 5/9 with forward curves. The B2 passes 7/9 on MuJoCo at goals its body fits, but only 2/6 on
Isaac, where it can slide back after it stops on a slope.**

A mission sends the robot to goal A, cancels, sends it again, then sends it to goal B close to a blocked slope. It
passes when the robot stops within 0.30 m of each goal in simulator truth. The heading is not checked.

**December 27:** most later aborts on hills had the robot standing on a blocked map cell. Clearing
those cells raised the passes from 8 to 15 of 30 and is now on by default
([rules](../v4-footprint-clearing-2026-12-27/README.md), [result](../repeats-2026-12-29/README.md#hill-costmap-decision)).

## The mirrored map

The terrain generator wrote each occupancy image upside down: the blocked slopes were in the wrong places. Heights,
simulated worlds, meshes and the localizer's surface were right. The maps were regenerated on December 25:

| Map | Cells that changed |
|---|---|
| `generated_flight_ridges` | 40.9% |
| `generated_hills` | 16.3% |
| `generated_ridges` | 7.0% |
| `generated_hills_legged` | 0.7% |

- **Affected:** the December 18 round and rounds 1–10 here. Their counts stand as measured, on a wrong map.
- **Not affected:** walking, driving and flight lines on generated terrain, which do not use this map, and the
  imported Rostock terrain, whose map was not mirrored.
- **Your own terrains:** a terrain generated before December 25 must be generated again.
- **Test:** `test_occupancy_is_not_mirrored` uses an asymmetric terrain.

## Results on the corrected map

"Forward curves" is the new default on generated terrain; "earlier planner" is `spin_in_place:=true`.

| Round | Robot and map | Planner | Passed | Per simulator |
|---|---|---|---|---|
| 11 | Go2, 25° | forward curves | 15/18 | Gazebo 6/6, MuJoCo 5/6, Isaac 4/6 |
| 12 | Go2, 25° | earlier | 6/18 | MuJoCo 3/6, Isaac 2/6, Gazebo 1/6 |
| 21 | Go2, 25° | forward curves, final settings | 5/9 | Gazebo 2/3, MuJoCo 2/3, Isaac 1/3 |
| 24 | Go2, 15° | forward curves, final settings | 5/6 | MuJoCo 3/3, Gazebo 2/3 |
| 13 | A1, 25° | forward curves | 0/6 | |
| 16 | A1, 25° | earlier | 2/6 | |
| 17 | A1, 25° | forward curves, final settings | 1/6 | |
| 18 | A1, 25° | earlier, final settings | 0/6 | |
| 19 | A1, 15° | forward curves, final settings | 4/6 | Isaac 3/3, MuJoCo 1/3 |
| 20 | A1, 15° | earlier, final settings | 2/6 | Isaac 2/3, MuJoCo 0/3 |
| 14 | B2, 25° | forward curves | 3/3 | MuJoCo |
| 22 | B2, 25° | forward curves, final settings | 2/3 | MuJoCo |
| 15 | G1, 25° | its default | 0/1 | MuJoCo, 0.352 m off |
| 23 | A1, Go2, B2, flat `nav_obstacle` | their defaults, final settings | 8/8 | |

"Final settings" are a planner tolerance of 0.05 m instead of 0.125 m and, for the A1, a goal tolerance of 0.15 m
and an approach speed of 0.3 m/s. The B2 rounds choose goal B so that its 1.10 × 0.50 m body fits there; the earlier
missions chose goals by a radius, and some of those overlapped the blocked slope.

**The goals differ between rounds.** A seed does not fix them, because the start pose varies by centimetres. Rounds
are therefore not paired, and small differences in the counts mean little.

**Tight goals decide the outcome.** Round 21 scored lower than round 11, so round 25 sent the Go2 to the same eight
goal pairs with each planner tolerance, in MuJoCo and Gazebo. Goal B was 0.30–0.32 m from a blocked slope in all eight:

| Planner tolerance | Passed | Gazebo | MuJoCo |
|---|---|---|---|
| 0.05 m (kept) | 12/16 | 7/8 | 5/8 |
| 0.125 m (before) | 10/16 | 7/8 | 3/8 |

This shows no loss from the smaller tolerance. One goal pair, A (3.75, 5.85) to B (1.45, 0.95), failed in all four
runs and in the similar Isaac run of round 21: Nav2 stopped the robot about 0.9 m short for "collision ahead". The next
section gives the cause.

## Why the robot stopped for "collision ahead"

Nav2's Hybrid-A* planner (1.1.20) ends each path with a curve. It checks every point of that curve rounded down to its
map cell, then returns the unrounded points. The path the robot gets is therefore shifted by up to one cell, 0.1 m here,
in x and y. For this goal pair the last curve overlapped a blocked corner by up to 0.09 m, and the controller refused it.

`AnyPosePlanner` now checks the path it was given, with the robot's outline, at every point and halfway between them. A
path that overlaps gives way to the next goal pose. If none fits, it uses the one with the fewest overlaps and logs
"No plan clears the obstacles"; that happened in 3 of the 44 runs with the check below. The planner also keeps half a map cell (0.05 m) more room.

The same eight goal pairs in MuJoCo and Gazebo:

| Round | Planner | Passed | Gazebo | MuJoCo |
|---|---|---|---|---|
| 27 | without the check, no extra room | 12/16 | 7/8 | 5/8 |
| 27 | without the check, 0.05 m extra room | 11/16 | 7/8 | 4/8 |
| 30 | with the check, 0.05 m extra room, each pair twice | **28/32** | 16/16 | 12/16 |

Goal pair 2 went from 0/4 to 4/4. Round 30 ran after round 27, not interleaved with it. Its four failures are two goal
pairs (1 and 3) on MuJoCo. In three of them Nav2 reported success, but the robot really was 0.36–0.54 m away.

The other robots and the Go2's own goals, before and after:

| Robot and map | Without the check | With the check |
|---|---|---|
| Go2, 25° | round 28: 4/6 (MuJoCo 2/3, Isaac 2/3) | round 31: 6/6 |
| B2, 25°, MuJoCo | rounds 14 and 22: 5/6 | round 33: 2/3 |
| A1, 15°, MuJoCo | round 19: 1/3 | round 33: 1/3 |

The A1's two MuJoCo failures happened with the same two seeds in both rounds.

## The G1

The G1 plans as a circle with Nav2's 2D planner, so the check above does not apply to it.

| Round | Change | Map | Passed |
|---|---|---|---|
| 15 | none | 25° | 0/1 |
| 26 | position estimate fixed (below) | 25° | 1/6 |
| 29 | and goals its 0.60 m body fits | 25° | 4/6 |
| 32 | repeated | 25° | 3/6 |
| 34 | and gentler slopes | 15° | **5/6** (Isaac 3/3, MuJoCo 2/3) |

- **Position estimate.** Standing corrections now use the corners of its flat soles instead of one point, and the
  filter takes the turning rate from the legs instead of the raw gyro. In a recorded run the heading drift fell from
  8.3° to 2.9° over 529° of turning, and the median position error from 0.25 m to 0.12 m.
- **Steep slopes.** In the failed Isaac run of round 32 it was commanded 0.35 m/s uphill and moved 0.03–0.08 m/s, then
  slid sideways towards a blocked slope. On the 15° map no mission was aborted; the one failure stopped 0.318 m away.

## The B2 on Isaac

| Round | Map and goals | Passed | Failures |
|---|---|---|---|
| 35 | 25°, its own goals | 1/3 | one ended 0.367 m off after Nav2 reported success, one aborted for "collision ahead" |
| 36 | 25°, the goals of round 35 seed 1, three times | 1/3 | 0.319 m and 0.311 m off after Nav2 reported success |
| 35 | flat `nav_obstacle` | 2/3 | one aborted for "collision ahead", 0.391 m from goal B |

In all three failures after a reported success, the robot had come closer to the goal and then moved backward at
0.1–0.2 m/s with no command.

`stop_screen.py` tests this without Nav2: twelve short walks, each followed by 6 s without a command. A robot stands if
it moves slower than 0.02 m/s over the last 2 s. One run each:

| Robot | Flat ground | 25° map |
|---|---|---|
| B2, Isaac | stands 12/12 | stands 9/12; slid back 0.18 m and 0.45 m, nose uphill on 5–7° |
| B2, MuJoCo | stands 12/12 | stands 12/12, but creeps at up to 0.017 m/s and once slid 1.3 m before it stood |
| Go2, Isaac | stands 12/12 | stands 11/12; the other at 0.027 m/s |

The robots stopped at different places, so the columns compare robots only roughly. The B2's walking policy does not
hold its position on a slope, and it does not walk at commands below 0.4 m/s, so Nav2 cannot correct a small error.
No setting was changed for this. The October finding that the B2 keeps drifting after a stop on flat ground in Isaac did
not recur.

## What changed

- **Planner.** On generated terrain the Go2 and A1 now plan forward curves with their whole body, as the B2 does. The
  earlier planner treats the robot as a point.
- **Goals beside obstacles.** `AnyPosePlanner` (`robot_lab_controller`) wraps the planner. When the robot has little
  room at the requested pose, it tries other headings and points up to 0.10 m away, the roomiest first.
- **Path shape.** The path smoother is off and the shortcut to the goal is limited to 1.5 m. Both ignored costs, and
  took the B2's room beside a slope from 0.15 m to none.
- **Local costmap.** On generated terrain it now also holds the map. The filtered scan never shows a blocked slope,
  so the controller used to cut across one and then stand in blocked cells.
- **Foot heights.** Between scan matches, `terrain_localization` corrects the position with the relative heights of
  four standing feet.
- **Rolling feet.** Leg odometry accounts for ball feet rolling over their contact. Its forward distance went from
  0.91–0.94 to 0.97–1.00 of the true one.
- **Recovery moves.** The A1 and B2 use 0.4 m/s, because they barely move at Nav2's default.
- **Path check.** See "Why the robot stopped" above.
- **Flat feet.** Leg odometry and foot-height corrections use the sole corners of robots with flat feet (G1).
- **Goal tolerance.** The Go2 and A1 stop within 0.15 m by their own estimate (0.25 m and 0.2 m before).

Foot heights, median position error during live runs:

| Go2 on | Before | With foot heights |
|---|---|---|
| Gazebo | 0.034–0.045 m | 0.028–0.040 m |
| Isaac | 0.036–0.064 m | 0.022–0.028 m |
| MuJoCo | about 0.082 m | 0.071–0.081 m |

Replaying recorded runs offline gave mixed results: better in four of the seven compared, unchanged in two, and in one
B2 run the peak error grew from 0.535 m to 0.744 m.

## Limits

**Note, January 1, 2027:** the uphill stalls of the A1 and the G1 came largely from the simulators. Feet crept on MuJoCo
([contacts](../r12-mujoco-foot-creep-2026-12-31/README.md)), and the terrain on Isaac lacked its declared friction
([friction](../r12-isaac-terrain-friction-2027-01-01/README.md)). With both repaired the A1 and the G1 each pass 3 of 3 on
the 25° map on Isaac. The limits below are what was seen on December 25.

- **A1:** its gait stalls uphill on 18–24° slopes, on MuJoCo and Isaac, even at 0.3–0.4 m/s. No planner setting fixes
  that. Use a terrain with a 15° slope limit.
- **G1:** its gait stalls uphill on the 25° map. Use a 15° slope limit.
- **MuJoCo, tight goals:** the Go2 can report a goal as reached 0.36–0.54 m from it (goal pairs 1 and 3). By
  its own estimate it was 0.07–0.30 m nearer than it really was.
- **Slipping:** a robot sliding on a slope can report a goal as reached and then slide back.
- **B2:** it can slide back after stopping on a slope, mostly on Isaac (2/6). Give it goals on level ground.

## Rounds on the mirrored map (history)

| Round | What | Passed |
|---|---|---|
| 1 | Go2, current default walk | 7/9 |
| 2–5 | B2 and two Go2 checks while the planner was changed | 1/5, 1/3, 0/3, 2/3 |
| 2-stopped | B2, stopped before it had a result | – |
| 6 | all robots | 11/18 |
| 7 | Go2 and A1 | 11/16 |
| 8 | Go2 | 8/9 |
| 9 | A1 6/6, Go2 5/9, flat 2/2 | 13/17 |
| 10 | Go2, earlier planner | 5/9 |

## Files

- `run_round.sh`: runs a round. `GOALS="--goal-a X Y --goal-b X Y"` fixes the goals.
- `stop_screen.py`: the stop test; its reports are in `results/stops/`.
- `results/`: one JSON file per mission. In rounds 25, 27 and 30 the "seed" is the number of the goal pair. Rounds 26 and
  28 also hold Go2 runs made with intermediate settings.
- Bags and logs: `/workspace/molar/robot_lab_runtime/v4-terrain-nav-moe-20261225/`.
- The mirrored maps: `/workspace/molar/robot_lab_runtime/terrain-maps-mirrored-20261225/`.
