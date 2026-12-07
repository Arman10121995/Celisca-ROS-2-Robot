# V7: two robots taking the Open-RMF lift in turn (December 7, 2026)

**Status: not passed, 0/3 (and one superseded run). Lift exclusivity held:
the two bodies were never in the car together. Every run deadlocked at a
landing: `fleet_facility` has one landing lane per floor, used both to board
and to leave the car, and the robot waiting for the lift parks in it. The
first run also showed that a Bumperbot in an `rgbd: false` session cannot
move: its scan guard holds it, the lidar fault first seen on November 14 (R10.3).**

## Protocol

**Session.** `session.yaml`: `fleet_facility` on Gazebo with RMF on. Both
robots start on L0: MOLAR at (1.5, 0) and the Bumperbot `bravo` at (−2, 1).

**Probe** (`lift_turns.py`, new). It uses the normal `/fleet/rmf/control`
patrol interface:

1. MOLAR to `L1_landing`.
2. Once MOLAR has arrived, two orders at the same moment:
   - MOLAR to an L0 waypoint at least 1.5 m from the lift (`p12`);
   - bravo to `L1_landing`.

   L1 has a single landing, so the two must take the lift in turn.
3. Once bravo has arrived, bravo back to its L0 waypoint.

**Arrival.** Judged from the fleet state:

- the robot is on the right floor with the right active map;
- its truth is within 0.20 m of the waypoint;
- it is still for 1 s, idle, with no RMF route.

**Pass.**

- All four arrivals.
- Never both bodies inside the car area.
- At least 0.5 m between the robots on a shared floor.
- A 900 s budget per run.

## Results

| Run | Arrivals | Both in car | Closest on one floor | Where it stopped |
|---|---|---|---|---|
| `first-rgbd-off/` (session with `rgbd: false`) | MOLAR L1 at 127 s, MOLAR L0 at 292 s | 0 | 3.64 m | bravo never moved from its spawn |
| turns-1 | MOLAR L1 at 140 s | 0 | 0.79 m | MOLAR inside the car on L0; bravo waiting at the L0 approach |
| turns-2 | MOLAR L1 at 136 s | 0 | 0.87 m | the same as turns-1 |
| turns-3 | MOLAR L1 at 137 s | 0 | 1.48 m | bravo inside the car on L1; MOLAR waiting at the L1 landing |

### The superseded run: Bumperbot held by its scan guard

**What happened.** With `rgbd: false` (the session of the fleet-peer round,
where bravo stayed parked), turn-taking itself worked:

- bravo was held `waiting` while MOLAR's lift session ran;
- once the lift was free, bravo stayed `navigation` at its spawn for 10 min
  with the reason `scan footprint proximity`;
- RMF re-issued its route every ~96 s.

**Cause.** This is the November 14 finding from the R10.3 swarm runs (`rgbd:false` leaves a −inf
sector in the Bumperbot lidar). The session now uses `rgbd: true`.

### The deadlock: one lane to board and to leave

**turns-1 and turns-2.**

1. RMF sent bravo to the L0 approach (1.80, 0) to wait for the lift while
   MOLAR rode down.
2. MOLAR arrived inside the car on L0 (3.89, 0) and had to leave through
   that lane.
3. Its exit was refused for the rest of the run, `scan footprint proximity`,
   then `yielding to measured blocking`.
4. Bravo was idle at the approach, waiting for a lift that MOLAR still
   occupied.

**turns-3** is the mirror case:

1. RMF gave the lift to bravo first, and bravo rode up while MOLAR waited at
   the L1 landing.
2. Bravo could not leave the car on L1 (3.62, 0) past MOLAR.

**Why the layout causes it.**

- The facility's transport layout (`infrastructure.yaml`) puts every landing,
  approach and exit on the car's centre line (y = 0), at x 1.75–2.3.
- The RMF building graph's only waypoints next to the lift are these.
- The native transport queue parks waiting robots in `parking_slots` at
  (1.5, ±2.5). Under RMF, a robot waits for the lift at the lane's entry
  waypoint, which is the exit path.

**Next.**

- Give each floor an RMF waiting spot off the exit lane, for example a side
  approach. RMF must hold the next passenger there until the previous one has
  left the landing.
- Then re-run MOLAR's measured single-robot lift trips and these turns.
- This changes the facility layout that MOLAR's lift round trips were
  measured on, so it was not done in this round.

## Files

- `lift_turns.py`, `session.yaml`, `run_case.sh`, `run_round.sh`: the
  protocol.
- `progress.txt`: exit codes.
- `turns-*-mission.json`: the probe results, without the full fleet state.
  The full traces are in the runtime folder.
- `first-rgbd-off/`: the superseded run.
- `runtime-sha256.txt`: hashes of the launch and probe logs and traces in
  `robot_lab_runtime/v7-lift-turns-20261207`.
