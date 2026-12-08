# V5: a car and a crowd cross the drone's route (December 8, 2026)

**Status: implemented, experimental. 3/3 in the final configuration, after
four superseded rounds.**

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
  - **Using the camera's view.** The depth decoder passes the camera's view
    in the map frame (position, heading, horizontal half-angle, 8 m range).
    Each cluster then carries the two ends of its main horizontal axis,
    each flagged as clipped when it is within 3° of the side of the view or
    near the range limit. A large cluster counts as moving when an
    unclipped end moved at 0.3 m/s or more, compared with the latest frame
    at least 0.6 s back in which that end was also unclipped. Two such ends
    must agree.
- **Walkway lines** (`WalkwayMemory`; `px4_planning.walkway`).
  - Each moving track seen in the current frame also marks its line of
    travel, extended 8 m beyond both ends of where it was seen.
  - The line's direction is the track's own observed travel over at least
    1 s: at least 0.5 m long, with no point more than 0.25 m off the chord.
    Lines from the Kalman velocity ran diagonally for groups that merged
    and split.
  - The walkway hold (look both ways, then cross or overfly) now meets these
    lines as well as the swept columns.
  - Map filtering still uses only the observed swept columns, so nothing
    static is removed along an extended line.
  - The walkway scan stops walking the route once it is past the lookahead
    with nothing found.
- **Planner diagnostics.**
  - The sensor-loss state now carries its reason: the depth decode error,
    or how long there has been no depth frame.
  - The obstacle state lists up to 12 walkway lines, and the probe records
    them once a second.
- **Tests.**
  - **Tracker:** a crossing car is tracked as moving; scenery coming into
    view is not.
  - **Walkway lines:** they extend past where a group was seen, and ignore
    coasting and slow tracks.
  - **Planner:** it holds at a walkway known only from an extended line.
  - **Final configuration:** a half-visible car, and lines that follow
    observed travel rather than a swinging velocity, are covered too.
  - **Result:** 30 tracker, floor-filter, walkway and planner-interrupt
    tests pass (`view-tests.log`).

## Results

| Round | Run | Goal | Closest person | Closest car | Holds / replans / evasions | Result |
|---|---|---|---|---|---|---|
| Final: view-aware tracks, observed-travel lines, 50 m field (`view-*`) | 1 | 172 s | 1.718 m | 1.947 m | 2 / 0 / 0 | **passed** |
| | 2 | 190 s | 1.895 m | 1.961 m | 2 / 1 / 1 | **passed** |
| | 3 | 158 s | 2.261 m | 1.985 m | 1 / 1 / 1 | **passed** |

Every final run landed 17.9–18.4 s after the camera was cut. The only
sensor-loss reason recorded was the intended one ("no depth frame").

**Vehicle tracking stays weak.** A moving track wider than 1.5 m (the car)
appeared in 2–14 of about 170 one-second samples per flight, against 4–5
before the view-aware check. The car was avoided mostly because the drone
crossed above it.

**Why the camera limits it.**
- Most car sightings were near the 8 m depth limit. There the visible part
  of a car crossing sideways is the chord inside the range circle, which
  hardly moves while the car drives through it. That looks the same as
  scenery and cannot be told apart from one camera.
- Closer in, the 72° view is cut on both sides by the 4.2 m car for much of
  its crossing.

## Superseded rounds

| Folder | Run | What happened | Change |
|---|---|---|---|
| `superseded-first-round/` | 1 | passed (person 1.387 m, car 2.009 m) | — |
| | 2 | sensor-loss landing at x 8.8 before the goal | the reason was not recorded; diagnostics added |
| | 3 | **0.253 m from a person.** The group, seen walking away from the route, turned back out of the camera's view; the swept columns covered y −2 to −8, not the route at y = 0, so no walkway hold was made | walkway lines |
| `superseded-walkway-round/` | 1 | passed (person 1.882 m, car 2.04 m; 4 walkway holds) | — |
| | 2 | passed narrowly (person 0.681 m, car 0.70 m) | see below |
| | 3 | sensor-loss landing at x 8.8, reason "Insufficient valid depth" | 50 m field |
| `superseded-field-round/` | 1–3 | passed (people at least 1.683 m, car 1.702 m) | lines from observed travel (walkway run 2's diagonal lines) |
| `superseded-travel-round/` | 1, 2 | passed (people 1.676 and 1.612 m) | — |
| | 3 | passed narrowly: **0.742 m** from a person | walkway list recorded for diagnosis; view-aware vehicle tracks |

**Walkway run 2.** The group was seen as a merged cluster whose velocity
had a sideways component. Some of the extended lines therefore ran
diagonally and already covered the drone. A drone already inside a walkway
gets only the evasive climb, not a hold, so it crossed 0.6 m above heads.

**Travel run 3.** The group repeated the first round's case: it walked away
from the route, out of view at about 104 s, and turned back. The drone kept
executing at 1.2 m until it climbed at 108 s. Which walkway lines existed
then was not recorded; the probe now records them. The final round did not
repeat the case closer than 1.7 m.

**The field edge.** Over walkways the drone flies at up to 3.4 m, where its
level depth camera first meets the ground about 6 m ahead. On the 30 m
field the ground ends at x = 15, so near the x = 10 goal the camera looked
past the edge into empty space. The planner caps its overflight height on
the assumption that the ground continues, as it does in real terrain, so
the test world was made 50 m instead.

## Limits

- **Vehicle tracking** is weak (above). A car that crosses at the drone's
  height without an overflight remains untested.
- **A group that turns back out of view** can still reach the route before
  a walkway hold. Over the six flights with observed-travel lines the
  closest approach was 0.742 m.
- **Scope.** Three runs of the final configuration, one world and one
  route. Gazebo only.

## Reproduce

```bash
docs/status/evidence/v5-traffic-2026-12-08/run_view.sh       # tests, build, three flights (final configuration)
```

**Files.**

- **Scripts.** `run_round.sh`, `run_walkway.sh`, `run_field.sh` and
  `run_travel.sh` produced the superseded rounds; `progress.txt` holds
  their exit codes.
- **Runtime.** Logs, launch output and reports are on the SSD under
  `robot_lab_runtime/v5-traffic-20261208`. Their hashes are in
  `runtime-sha256.txt`.
