# V4: legged navigation on generated terrain, repeated on a corrected map (December 25, 2026)

**Status: implemented, experimental. The navigation map of every generated terrain was mirrored north–south until
this round; it is now correct. On the corrected 25° map the Go2 passes 15/18 missions with forward curves against 6/18
with the earlier planner. The A1 cannot walk that map and needs the 15° one (4/6). The B2 passes 5/6 on MuJoCo at
goals its body fits. The G1 still fails (0/1).**

A mission sends the robot to goal A, cancels, sends it again, then sends it to goal B close to a blocked slope. It
passes when the robot stops within 0.30 m of each goal in simulator truth. The heading is not checked.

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
runs and in the similar Isaac run of round 21: Nav2 stops the robot about 0.9 m short for "collision ahead". Its
cause was not found.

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

- **A1:** its gait stalls uphill on 18–24° slopes, on MuJoCo and Isaac, even at 0.3–0.4 m/s. No planner setting fixes
  that. Use a terrain with a 15° slope limit.
- **G1:** few of its scanner's returns hit the ground and no foot updates are made, so its position estimate drifts:
  0.066 m off by its own estimate, 0.352 m in truth.
- **Slipping:** a robot sliding on a slope can report a goal as reached and then slide back.
- **B2** was measured on MuJoCo only.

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
- `results/`: one JSON file per mission. In round 25 the "seed" is the number of the goal pair.
- Bags and logs: `/workspace/molar/robot_lab_runtime/v4-terrain-nav-moe-20261225/`.
- The mirrored maps: `/workspace/molar/robot_lab_runtime/terrain-maps-mirrored-20261225/`.
