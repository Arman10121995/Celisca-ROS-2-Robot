# V5: drone flights past people who react to it (December 8, 2026)

**Status: implemented, experimental; 3 of 3 passed.** Until now the people
in the drone's flight worlds walked a fixed script. In the new world
`aerial_moving_reactive` they respond to the drone:

- **walker 0** stops while the drone is within 3 m (horizontally) and
  walks on once it is 4 m away;
- **walker 1** turns back each time the drone comes within 3 m.

The drone's tracker and planner therefore see people whose motion changes
because of the drone.

## The protocol

The [November 22 moving-walker flight](../v5-drone-moving-2026-11-22/README.md),
with `scripts/qualify_drone_moving.py --map aerial_moving_reactive
--reactive-walkers`:

- **Vehicle.** PX4 X500 with the depth camera, RTAB-Map and the
  observed-obstacle route layer, in Gazebo.
- **Flight.** From (−10, 0) to (10, 0, 1.2).
- **Sensor loss.** The depth camera stops 3 s after arrival.

A run passes when:
- the goal is reached;
- the drone responds to the moving people at least once;
- every true drone–walker distance stays above 0.6 m;
- the drone holds and lands after the camera loss;
- at least one walker reacted.

## How the people react

Gazebo actors cannot be moved from outside, so in the new world the two
people are visual-only cylinder models (`walker_0` at x = 0, `walker_1` at
x = 5) that the probe moves.

- **Driving.** A thread in the probe calls Gazebo's `set_pose` service at
  20 Hz, along the same back-and-forth schedule as the `aerial_moving`
  actors (`tools/gen_aerial_moving.py`).
- **Reacting.** The walker reacts to the drone's true position, which comes
  from `/px4/odometry_truth`. Each walker's own clock stops (walker 0) or
  runs backwards (walker 1).
- **Truth.** The poses the thread sets are the walker truth for the distance
  check. They are recorded in the report with every reaction.
- **Registration.** The map has entries in `sim_maps.yaml` and in the
  registry's `environments.yaml`.

## Results

| Run | Result | Reactions | Closest walker 0 / walker 1 | Responses | Goal reached | Camera loss → hold / land |
|---|---|---|---|---|---|---|
| 1 | **pass** | walker 0 stopped; walker 1 turned back twice | 3.35 m / 3.42 m | 2 walkway holds, then overflight | 149 s | 1.72 s / 18.0 s |
| 2 | **pass** | walker 0 stopped; walker 1 turned back 3 times | 1.73 m / 3.48 m | 2 walkway holds, then overflight | 157 s | 1.91 s / 17.8 s |
| 3 | **pass** | walker 0 stopped; walker 1 turned back 3 times | 3.21 m / 3.28 m | 2 walkway holds, then overflight | 137 s | 1.73 s / 17.8 s |

**Reading.**

- Every reaction came while the drone flew over a walkway at 3.3–3.6 m,
  at 2.9–3.0 m horizontal distance.
- Because walker 1 turned away, it stayed 3.3–3.5 m from the drone. On
  November 22 the scripted walkers came within 1.79–2.25 m.
- The drone kept its November strategy: two look-both-ways holds, then
  overflight. Neither replanning nor evasion was triggered.
- In run 2 walker 0 was on the route line (y = 0.01) when the drone came
  within 3 m, so it stopped there and the drone passed over it at 1.73 m.
  A person who freezes under the flight path is the case the 0.6 m contact
  limit guards.

## Superseded rounds

| Folder | What went wrong | Fix |
|---|---|---|
| `first-xml-comment/` (3 runs) | The world file's XML comment contained `--`, which XML forbids, and PX4's world preparation could not parse it. All three runs stopped at "FCU ready". | The comment was reworded. |
| `second-protobuf/` (1 run, stopped) | The walker thread died on import: the user-site protobuf rejects the system `gz.msgs10` Python messages, which an older protoc generated. | The probe now uses protobuf's pure-Python implementation. |
| `third-ceiling-2.6m/` (1 run, stopped) | People reacted only to a drone below 2.6 m. The drone overflew both walkways at 3.5 m, so nobody reacted. | People now react to a drone within 3 m horizontally at up to 5 m height. |

**Interrupted runs.** Stopping the probe also left its launch, PX4 and
Gazebo running: a second SIGINT, from `timeout`, interrupted the probe's
cleanup. The cleanup now ignores further interrupts.

## Limits

- **Two people.** The reaction is a fixed rule, stop or turn back; there is
  no crowd and no path choice.
- **Visual only.** The walkers cannot collide with anything, as before.
- **One strategy exercised.** The drone overflew every time, so the people's
  reactions did not change its plan.

## Files

- **Scripts.** `run_round.sh` (three runs; it rebuilds the map, bringup and
  registry packages first) and `run_after_v5.sh`, with `progress.txt`.
- **Results.** `run-*-report.json`.
- **Runtime.** Logs are in `robot_lab_runtime/v5-reacting-people-20261208`;
  hashes are in `runtime-sha256.txt`.
