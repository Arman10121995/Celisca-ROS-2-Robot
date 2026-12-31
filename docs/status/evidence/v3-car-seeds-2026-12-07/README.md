# V3: the car mission with more seeds and a second map (December 7, 2026)

**Status: measured, 35/36. The Ackermann, rear-steer and anti-Ackermann cars
ran on all four backends: `nav_obstacle` with seeds 2 and 3 and
`nav_warehouse` with seed 1. The one failure is reproducible (0/3). On
MuJoCo, the rear-steer car's seeded goal B sits behind a 0.6 m gap beside a
pallet. The goal selector counts that gap as passable only through a
floating-point rounding, and the car's footprint check refuses it.**

## Protocol

This is the cars' [November 21 mission](../v3-car-matrix-2026-11-21/README.md):

- **Launch.** `scripts/sim_nav_mission.sh <sim> <car> <map> <out>`
  launches `mode:=nav`.
- **Mission.** `sim_nav_mission.py --seed N --max-yaw-error-deg 0` runs:
  - goal A, a detour, cancelled after one second and then resumed;
  - goal B, near an obstacle.
- **Judged by truth.** Position within 0.30 m; heading is not checked, as in
  the October car protocol.
- **Changes from November.** November used seed 1 on `nav_obstacle` only.
  This round adds seeds 2 and 3 there and `nav_warehouse` with seed 1.
- **Lock.** One lock hold per run (`run_round.sh`).

## Results

| Backend | Ackermann obstacle | Ackermann warehouse | Rear-steer obstacle | Rear-steer warehouse | Anti-Ackermann obstacle | Anti-Ackermann warehouse |
|---|---|---|---|---|---|---|
| Gazebo | 2/2 | 1/1 | 2/2 | 1/1 | 2/2 | 1/1 |
| MuJoCo | 2/2 | 1/1 | 2/2 | **0/1** (repeats 0/2) | 2/2 | 1/1 |
| PyBullet | 2/2 | 1/1 | 2/2 | 1/1 | 2/2 | 1/1 |
| Isaac | 2/2 | 1/1 | 2/2 | 1/1 | 2/2 | 1/1 |

In passing cells goal B ended 0.08–0.24 m from the goal, and the resumed
goal A 0.006–0.114 m.

## The failed cell

**What happened.** On MuJoCo the rear-steer car's goal B was (3.875, −1.175).
That is 0.30 m from the east face of a pallet in the warehouse aisle. The
car drove at the pallet's west face and stopped about 0.37 m short with Regulated
Pure Pursuit's "collision ahead". It then backed up, retried and ran out of
recoveries after about 25 s. Two repeats (`run_repeat.sh`, `repeats/`) did
the same, 1.85 m short.

**Why.**

- The pallet fills the aisle except for two gaps 0.6 m wide, one on each side.
  Their centre-line clearance is 0.30 m.
- `sim_nav_mission.choose_goals` counts a cell passable at clearance > robot
  radius + 0.05 m. The robot radius defaults to 0.25 m, so a cell needs more
  than 0.30 m.
- The gap's distance-transform value is 0.30000000000000004, so it passes by
  rounding alone.
- The car (0.34 × 0.52 m footprint, with costmap inflation) cannot follow a
  path through that gap.

**Other cells.**

- The other cars' and backends' seed-1 warehouse goals were elsewhere: x ≈
  −8.6, or x ≈ 2.0–2.2 on this side of the pallet. Small differences in where
  goal A ended change the reachable set the seeded choice draws from.
- PyBullet's and Isaac's rear-steer goals were at x ≈ 2.0–2.2 and passed.

**Decision.**

- The selector stays unchanged. A tolerance or a per-car radius would move
  every seeded goal already recorded.
- The cell stays a failure, with this cause recorded.
- December 31: other planner and controller settings were
  [tried offline](../v13-rear-steer-warehouse-2026-12-31/README.md); none is adopted.

## Index and matrix

- **Index.** `mission-batch.yaml` adds the 36 first-run reports to the
  runtime evidence index.
- **Revision.** The source hashes are at revision `235a554a`, the installed
  build the round ran.
- **Repeats.** They stay in `repeats/` and are not indexed.

## Limits

- One run per seed, except the repeated failed cell.
- Two maps.

## Files

- `runs/<sim>_<car>_seed<N>_<map>.json`: one report per cell.
- `repeats/`: the two repeats of the failed cell.
- `run_round.sh` and `run_repeat.sh`: the scripts.
- `progress.txt`: exit codes.
- `runtime-sha256.txt`: hashes of the launch logs, traces and reports in
  `robot_lab_runtime/v3-car-seeds-20261207`, without the TF bag databases.
