# V9: relocalization on two more maps, and a correction carried to its time (December 6, 2026)

**Status: implemented, experimental, opt-in (`localization_relocalize:=true`).
With the change below, the gyro bias passes 12/12 on `nav_maze` and
`small_house` (11/12 before it, 3/12 without relocalization), and clean runs
pass with no attempt.**

The [12-03 relocalization](../v9-relocalization-2026-12-03/README.md) was
measured on `nav_obstacle` only. This round adds two maps:
- **`nav_maze`.** Repeating corridors, where a scan might fit a similar but
  wrong place.
- **`small_house`.** Furnished rooms.

## Protocol

- **Mission.** Bumperbot's `nav_obstacle`-style mission (detour, cancel,
  resume A, near-obstacle goal B) on each map, judged by truth, seeds 1–3.
- **Backends.** MuJoCo and PyBullet, with the EKF on wheel odometry as on
  12-03.
- **Conditions.**
  - `gyro-reloc`: the 12-01 gyro bias (0.1 rad/s from 20 to 60 s), with
    relocalization;
  - `gyro-off`: the same fault without relocalization;
  - `clean-reloc`: no fault, with relocalization.
- **Corrections judged.** Every step in AMCL's map→odom transform larger
  than 0.2 m or 5° is judged against truth with the 12-03
  `check_corrections.py` (`corrections.json`, `carried/corrections.json`).
  AMCL's own steps are included.

## Results

| Condition | First round (`./`) | After the change (`carried/`) |
|---|---|---|
| gyro-reloc | **11/12** | **12/12** |
| gyro-off | 3/12 | (not rerun) |
| clean-reloc | 12/12, no attempt | 4/4 (seed 1), no attempt |

- **Without relocalization.**
  - Nine of 12 missions failed. Nav2 reported resume A reached while
    pointing 24–43° away from the goal heading in truth.
  - On `nav_maze` seed 1, goal B aborted 2.3 m from its target on both
    backends.
- **Correction size.** Under relocalization, every correction step before
  the failure below left the estimate within 0.21 m and 8.1° of truth. In
  `nav_maze`'s corridors, no correction moved the estimate to a wrong place.
- **Trade-offs.**
  - In the first round, 7 of 119 steps traded 0.05–0.13 m of position for
    5–8° of heading.
  - After the change, 4 of 119 steps made that trade.
  - One step (MuJoCo `small_house` seed 3, 41.2 s) made heading worse,
    from 6.6° to 10.1°. The record does not separate AMCL's own steps from
    relocalizations, so its source is not known; that mission passed.

### The failure, and the change

- **The failing run.** PyBullet `small_house` seed 1 aborted goal B. During
  a recovery spin, the health node found a good correction (−11.5°) for the
  scan at 90.0 s and sent it to AMCL stamped at that scan.
- **Why AMCL got it wrong.** AMCL integrates the odometry from the stamp to
  now, but its lookup failed: "Failed to transform initial pose in time …
  extrapolation into the future", which every gyro-reloc run logged 1–10
  times. AMCL then applied the pose without the motion since the scan, as
  though it belonged to its next update at 91.17 s.
- **The damage.** Odometry had turned 29° in between (TF bag), so
  map→odom stepped 37.4° and left the estimate 43.5° off in truth. The
  next correction, 2 s later, put it back to 0.1°, but the recovery had
  already failed.
- **What changed in the health node** (`localization_health.py`):
  1. **Carried forward.** An accepted pose is moved along odometry from
     the scan to the newest odom→base transform, and stamped there
     (`carry_forward`). AMCL's failed lookup then loses only the motion up
     to its next update.
  2. **Not while turning.** No search runs while odometry turns faster
     than 0.4 rad/s over the 0.25 s before the scan
     (`relocalize_max_turn_rate`). A deferral is not counted as an attempt;
     the next judged scan tries again.
- **After the change.** The same 12 gyro-reloc runs passed 12/12. No step
  left the estimate more than 0.16 m from truth. Six steps ended 6.5–13.4°
  off. Five of them had reduced the heading error, from 8.3–15.1°; the sixth
  is the 6.6° → 10.1° step above.
  - AMCL still logs the failed lookup, as expected. The message is now
    stamped at the newest odometry, which AMCL's current time is just past.
  - Deferrals for turning are not logged, so how often the turn limit
    acted was not recorded.

## Per run

The flags below mean passed/failed for the mission, resume A and goal B;
the error is goal B's final error by truth.

| Run | First round | After the change |
|---|---|---|
| MuJoCo `nav_maze` gyro-reloc s1/s2/s3 | ✓ ✓ ✓ | ✓ ✓ ✓ |
| PyBullet `nav_maze` gyro-reloc s1/s2/s3 | ✓ ✓ ✓ | ✓ ✓ ✓ |
| MuJoCo `small_house` gyro-reloc s1/s2/s3 | ✓ ✓ ✓ | ✓ ✓ ✓ |
| PyBullet `small_house` gyro-reloc s1/s2/s3 | ✗ (B aborted 2.37 m) ✓ ✓ | ✓ ✓ ✓ |
| gyro-off, `nav_maze` (both backends) | 0/6: resume A 26–43° off; s1 goal B aborted | — |
| gyro-off, `small_house` MuJoCo | 2/3 (s1 resume A 24° off) | — |
| gyro-off, `small_house` PyBullet | 1/3 (s2 B aborted 1.3 m, s3 20° off) | — |

## Limits

- Two backends and three seeds per cell. The rerun covers only the
  relocalization conditions; the clean check covers seed 1 only.
- The turn limit delays a correction during spins and turns in place; a
  0.1 rad/s bias builds up about 6° per second of delay.
- AMCL's failed lookup still costs the motion between the newest odometry
  and its next update, a few degrees at the 0.4 rad/s limit.
- The default stays off.

## Reproduce

```bash
docs/status/evidence/v9-relocalize-maps-2026-12-06/run_round.sh                                   # first round
VARIANT=carried CONDS=gyro-reloc docs/status/evidence/v9-relocalize-maps-2026-12-06/run_round.sh
VARIANT=carried CONDS=clean-reloc SEEDS=1 docs/status/evidence/v9-relocalize-maps-2026-12-06/run_round.sh
python3 docs/status/evidence/v9-relocalization-2026-12-03/check_corrections.py robot_lab_runtime/v9-relocalize-maps-20261206
```

Launch logs, TF bags and traces are on the SSD under
`robot_lab_runtime/v9-relocalize-maps-20261206` and `…-carried`. Their
hashes are in `runtime-sha256.txt`.
