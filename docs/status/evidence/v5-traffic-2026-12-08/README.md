# V5: a car and a crowd cross the drone's route (December 8, 2026)

**Status: implemented, experimental. 3/3 on the final world, after two
superseded rounds.**

The RGB-D X500 flight with moving obstacles now has a vehicle and a crowd,
the two cases V5 still listed after the
[reacting people](../v5-reacting-people-2026-12-08/README.md).

**Protocol.** It is the probe and pass rule of the moving-walker flight
(`scripts/qualify_drone_moving.py`) on Gazebo with RTAB-Map and observed
obstacles:

1. take off at (−10, 0);
2. descend to 1.2 m, and publish the goal (10, 0, 1.2) at the phase that
   meets the crowd;
3. fly to the goal;
4. cut the depth camera and land on sensor loss.

**Pass rule.** All of these must hold:

- the goal is reached;
- at least one hold, replan or evasion responds to a moving obstacle;
- every person stays more than 0.6 m from the drone (centre of the
  person's 1.8 m column);
- the drone stays more than 0.35 m from the car's box (0.6 m less a
  person's 0.25 m radius);
- the sensor-loss landing happens.

## What changed

- **New world, `aerial_moving_traffic`.** It is written by
  `tools/gen_aerial_moving.py`, which still reproduces `aerial_moving` byte
  for byte. It has the same four pillars and two kinds of traffic:
  - **a car,** 4.2 × 1.8 × 1.5 m, crossing at x = 3 m at 4 m/s, with a 2 s
    pause at each end, so about every 8 s;
  - **a group of five people,** crossing together at x = −3 m at 1 m/s
    (30 s loop).

  All are visual-only kinematic models, like the reacting people. The world
  also has `sim_maps.yaml` and registry entries (Gazebo only).
- **Probe: `--traffic`.**
  - It moves the six models along the generator's `TRAFFIC` schedule with
    one `set_pose_vector` request per 50 ms tick (the first round sent six
    single requests).
  - It records the poses it sets as truth.
  - It measures clearance to the car's box rather than its centre.
  - It records the planner's sensor-loss reasons.
- **Tracker: vehicles** (`aerial_tracking.py`).
  - Clusters wider than 1.5 m were always treated as scenery, so a car
    could never become a moving track.
  - A cluster up to 3 m now counts as moving while both ends of its
    horizontal extent shift together over 0.6 s.
  - Scenery coming into view fails this test: one end is its real edge, the
    other the edge of the view.
  - Clusters now carry their horizontal box.
- **Walkway lines** (`WalkwayMemory`; `px4_planning.walkway`).
  - Each moving track seen in the current frame also marks its line of
    travel, extended 8 m beyond both ends of where it was seen.
  - The walkway hold (look both ways, then cross or overfly) now meets these
    lines as well as the swept columns.
  - Map filtering still uses only the observed swept columns, so nothing
    static is removed along an extended line.
  - The walkway scan stops walking the route once it is past the lookahead
    with nothing found.
- **Planner diagnostics.** The sensor-loss state now carries its reason:
  the depth decode error, or how long there has been no depth frame.
- **Tests.**
  - **Tracker:** a crossing car is tracked as moving; scenery coming into
    view is not.
  - **Walkway lines:** they extend past where a group was seen, and ignore
    coasting and slow tracks.
  - **Planner:** it holds at a walkway known only from an extended line.
  - **Result:** 27 tracker, floor-filter, walkway and planner-interrupt
    tests pass (`walkway-tests.log`).

## Results

| Round | Run | Goal | Closest person | Closest car | Holds / replans / evasions | Result |
|---|---|---|---|---|---|---|
| Final, 50 m field (`field-*`) | 1 | 169 s | 1.683 m | 1.702 m | 1 / 4 / 4 | **passed** |
| | 2 | 171 s | 1.751 m | 1.948 m | 1 / 1 / 1 | **passed** |
| | 3 | 168 s | 1.745 m | 1.936 m | 1 / 1 / 1 | **passed** |

Every final run landed 17.8–18.1 s after the camera was cut. The only
sensor-loss reason recorded was the intended one ("no depth frame").

**Vehicle tracking is weak.** In the final runs a moving track wider than
1.5 m (the car) appeared in only 4–5 of about 170 one-second samples per
flight. The car was mostly avoided because the drone crossed above it, not
because it was predicted.

## Superseded rounds

| Folder | Run | What happened | Change |
|---|---|---|---|
| `superseded-first-round/` | 1 | passed (person 1.387 m, car 2.009 m) | — |
| | 2 | sensor-loss landing at x 8.8 before the goal | the reason was not recorded; diagnostics added |
| | 3 | **0.253 m from a person.** The group, seen walking away from the route, turned back out of the camera's view; the swept columns covered y −2 to −8, not the route at y = 0, so no walkway hold was made | walkway lines |
| `superseded-walkway-round/` | 1 | passed (person 1.882 m, car 2.04 m; 4 walkway holds) | — |
| | 2 | passed narrowly (person 0.681 m, car 0.70 m) | see below |
| | 3 | sensor-loss landing at x 8.8, reason "Insufficient valid depth" | 50 m field |

**Walkway run 2.** The group was seen as a merged cluster whose velocity
had a sideways component. Some of the extended lines therefore ran
diagonally and already covered the drone. A drone already inside a walkway
gets only the evasive climb, not a hold, so it crossed 0.6 m above heads.

**The field edge.** Over walkways the drone flies at up to 3.4 m, where its
level depth camera first meets the ground about 6 m ahead. On the 30 m
field the ground ends at x = 15, so near the x = 10 goal the camera looked
past the edge into empty space. The planner caps its overflight height on
the assumption that the ground continues, as it does in real terrain, so
the test world was made 50 m instead.

## Limits

- **Vehicle tracking** is weak (above). A car that crosses at the drone's
  height without an overflight remains untested.
- **Diagonal lines.** A merged cluster's sideways velocity can produce
  diagonal walkway lines that cover the drone, which then relies on the
  evasive climb.
- **Scope.** Three runs of the final configuration, one world and one
  route. Gazebo only.

## Reproduce

```bash
docs/status/evidence/v5-traffic-2026-12-08/run_field.sh      # build, three flights on the 50 m field
```

**Files.**

- **Scripts.** `run_round.sh` and `run_walkway.sh` produced the superseded
  rounds; `progress.txt` holds their exit codes.
- **Runtime.** Logs, launch output and reports are on the SSD under
  `robot_lab_runtime/v5-traffic-20261208`. Their hashes are in
  `runtime-sha256.txt`.
