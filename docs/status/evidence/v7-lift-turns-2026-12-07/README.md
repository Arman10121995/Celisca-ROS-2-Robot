# V7: two robots taking the Open-RMF lift in turn (December 7–8, 2026)

**Status: passed 3/3 (implemented, experimental) with two fleet fixes.**
MOLAR and the Bumperbot `bravo` took the lift in turn, up and back. The two
bodies were never in the car together, and they stayed at least 2.35 m apart
on a shared floor. Each run took 582–590 s. MOLAR's single-robot lift trip
still passes.

**The fixes.**

- **A landing gate in the fleet controller.** It keeps a waiting robot out
  of the landing lanes while another robot holds the lift.
- **The RMF adapter skips the start of a replanned path.** It no longer
  drives back to the vertex the robot already stands on.

**History.**

- **First round, 0/3.** Every run deadlocked at a landing.
- **Gate round, 1/3.**
- **Gate and start-vertex skip, 2/3.** That skip missed RMF's interpolated
  start point.
- **A superseded first run** showed that a Bumperbot in an `rgbd: false`
  session cannot move: its scan guard holds it (the lidar fault first seen on
  November 14, R10.3).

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

## First round (December 7): 0/3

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

**Options considered on December 7.**

- An RMF waiting spot off the exit lane on each floor would change the
  facility layout that MOLAR's lift trips were measured on.
- The fleet controller's landing gate (below) keeps the layout and holds the
  next passenger before it enters the lane.

## The landing gate (`gate/`, 1/3)

**What it does.** `robot_lab_utils/fleet_landing_gate.py` (new,
unit-tested) treats the car and every floor's landing zone as one resource.
A zone is the area within 1.5 m of the floor's exit pose.

- A fleet member may start toward a goal in a landing zone only while no
  other member is in the car or in any landing zone.
- Members already in the car or a zone are never held, so whoever holds the
  lift can always leave.
- The fleet controller applies it before its traffic check
  (`_landing_wait`). A held member waits where it is, with the reason
  "Waiting off the lift landing: …", under the queue's 1800 s budget.
- The facility layout and MOLAR's measured lift trips are unchanged.

**Result.**

- **gate-1 passed** (621 s).
- **gate-2 and gate-3 stopped at the L1 landing**, after MOLAR's first
  arrival.
  - When MOLAR was sent back down, RMF's path began at the L1 landing
    vertex, and AMCL put MOLAR 0.1 m past it.
  - Driving to that vertex meant a half turn on the narrow landing. The
    scan guard stopped the turn against the lift wall, and RMF re-issued
    the same path until the deadline.
- **The deadlock was gone.** No run blocked in a landing lane.

## Skipping the start vertex (`gate2/`, 2/3)

**Change.** The RMF adapter (`fleet_rmf_adapter.py`) counted a path's first
waypoint as reached when it lay within 0.2 m of the robot's estimate on its
floor.

**Result.**

- gate2-1 and gate2-2 passed (604 s and 592 s).
- gate2-3 stopped the same way as gate-2. The new path's first waypoint was
  not the landing vertex but RMF's own interpolated start, the robot's
  position. That was skipped, and the landing vertex behind it was still
  sent.

## Skipping every leading waypoint already reached (`gate3/`, 3/3)

**Change.** `fleet_landing_gate.leading_reached` (unit-tested) counts all
leading waypoints within 0.2 m of the robot on its floor as reached, except:

- lift-turn vertices (car exits and boarding turns), which are still driven;
- the final waypoint.

The adapter skips them.

**Results.**

| Run | MOLAR L1 | MOLAR back on L0 (`p12`) | bravo L1 | bravo home | Both in car | Closest on one floor |
|---|---|---|---|---|---|---|
| gate3-1 | 138 s | 310 s | 419 s | 585 s | 0 | 2.35 m |
| gate3-2 | 135 s | 312 s | 421 s | 590 s | 0 | 2.36 m |
| gate3-3 | 133 s | 306 s | 416 s | 582 s | 0 | 2.35 m |

- **The skip fired in every run.** In each session's events, the path that
  MOLAR received after arriving at the L1 landing went straight on toward
  the lift approach, with no second goal at the landing.
- **The landing gate held bravo once per run.**
- **Regression check.** MOLAR's solo Open-RMF lift round trip
  (`v7-rmf-lift-2026-12-07/run_case.sh`) passed after each change:
  - `solo-gate`: L1 111 s, L0 218 s;
  - `solo-gate2`: L1 108 s, L0 215 s;
  - `solo-gate3`: L1 109 s, L0 212 s.

## Files

- **Protocol.** `lift_turns.py`, `session.yaml` and `run_case.sh`.
- **Round scripts.** `run_round.sh`, `run_gate.sh`, `run_gate2.sh` and
  `run_gate3.sh`. The gate3 script runs the unit tests first.
- **Results.** `first-round-deadlock/`, `gate/`, `gate2/` and `gate3/` hold
  the probe results without the full fleet state, with their
  `progress*.txt`. The full traces are in the runtime folder.
- **Superseded run.** `first-rgbd-off/`.
- **Hashes.** `runtime-sha256.txt` covers the launch and probe logs and the
  traces in `robot_lab_runtime/v7-lift-turns-20261207`.
