# V9 on Gazebo and Isaac: the scan-fault strata, with the health monitor (December 1, 2026)

**Status: implemented, experimental. The scan-fault results hold on all
four backends. On nav_obstacle the localization health monitor flagged both
Gazebo successes that were wrong in truth, and no passing goal.** The
[November 28 protocol](../v9-harder-faults-2026-11-28/README.md) ran
unchanged on Gazebo and Isaac:
- Bumperbot `nav_obstacle` on goal seeds 1–3, with the same fault files;
- truth judging at 0.30 m and 15°, one lock hold per run;
- the [health monitor](../v9-localization-health-2026-12-01/README.md)
  recording;
- revision 727cdd9d.

| Condition | Gazebo | Isaac | MuJoCo (11-28) | PyBullet (12-01) |
|---|---|---|---|---|
| clean | **3/3** | **3/3** | 3/3 | 3/3 |
| phantom-near (ranges 0.6 m short, 20–50 s) | 0/3 | 0/3 | 0/3 | 0/3 |
| scan-delay (1 s, 20–60 s) | **3/3** | **3/3** | 3/3 | 3/3 |
| near-outliers (10 % at 30 %, 20–60 s) | **3/3** | 1/3 | 2/3 | 3/3 |

Recovery behaviours (spin, back-up, wait in the launch logs) ran only in
the failing runs:
- Gazebo phantom-near: 0, 3, 3;
- Isaac phantom-near: 3, 4, 3;
- Isaac near-outliers: 0, 3, 6.

## Findings

- **Phantom-near fails everywhere.** Scan ranges 0.6 m short for 30 s
  defeated every backend.
  - On Gazebo, Nav2 reported two goals reached far from where the robot
    was: seed 1 resume A, 0.84 m off with the estimate 0.90 m from truth;
    and seed 3 goal B, 0.90 m off with the estimate 0.79 m from truth.
- **Isaac's near-outlier failures are not localization failures.** Seeds 2
  and 3 aborted resume A 0.47 m and 3.70 m from the goal, with the
  estimate within 0.04–0.07 m of truth.
  - Their logs show RPP "collision ahead" 13 and 36 times, "Controller
    patience exceeded" twice, and one "no valid path".
  - The phantom points stopped the controller, which is the MuJoCo
    seed-3 failure mode of November 28.
- **The health monitor on nav_obstacle:**
  - It flagged both Gazebo successes wrong in truth, scoring 0.533 and
    0.081.
  - Every goal that passed scored at least 0.855 on Gazebo and 0.871 on
    Isaac, so there were no false alarms.
  - Isaac published no score in one clean run (seed 2), as in
    warehouse_demo; the cause is not found.
  - With the PyBullet round, the monitor has now flagged 5 of 5 truth-failed
    reported successes in walled worlds. In the open simple_office and
    warehouse worlds its scores were not usable on Gazebo.

## Gyro bias on Gazebo and Isaac (`run_gyro.sh`)

This is the December 1 IMU stratum: +0.1 rad/s on the IMU's angular
velocity, 20–60 s. Gazebo's EKF uses its wheel controller's odometry by
default. Isaac ran with `odometry_source:=wheels` and a clean baseline on
the same setting.

| Backend | gyro-bias | clean, wheel odometry |
|---|---|---|
| Gazebo | 0/3 | (3/3 above, default) |
| Isaac | 1/3 | **3/3** |
| MuJoCo (12-01) | 1/3 | 3/3 |
| PyBullet (12-01) | 1/3 | 3/3 |

A 0.1 rad/s gyro bias defeats the stack on every backend.

| Goal Nav2 reported reached | Truth | Estimate vs truth | Health | Flag |
|---|---|---|---|---|
| Gazebo seed 1, A | **21.8° off** | 0.16 m, 20° | 0.470 | degraded |
| Gazebo seed 1, B | pass | 0.02 m | 1.0 | healthy |
| Gazebo seed 2, B | **8.65 m off** | 8.62 m, 88° | 0.510 | degraded |
| Gazebo seed 3, A | **100.8° off** | 0.11 m, 101° | 0.365 | degraded |
| Gazebo seed 3, B | **6.90 m off** | 6.86 m, 86° | 0.709 | **missed** |
| Isaac seed 1, A | **38.4° off** | 0.12 m, 40° | 0.719 | **missed** |
| Isaac seed 1, B | pass | 0.11 m, 2° | 0.240 | **false alarm** |
| Isaac seed 2, A | **42.6° off** | 0.09 m, 46° | 0.383 | degraded |
| Isaac seed 3, A and B | pass | ≤ 0.12 m | 0.953 | healthy |

Bold marks truth failures and monitor errors.

The monitor flagged 4 of the 6 truth-failed reported successes here.
- **Gazebo seed 3 goal B scored 0.709 while 6.86 m and 86° from truth.**
  The scan matched the map at a wrong pose: nav_obstacle repeats the same
  wall-and-corner structure.
- **Isaac seed 1 resume A scored 0.719 with its heading 40° off.** The
  2 s window probably still held samples from before the heading went
  wrong.
- **Isaac seed 1 goal B was flagged (0.240) although the robot was 0.084 m
  from the goal and its estimate 0.11 m from truth.**

Across all V9 rounds in walled worlds, the monitor flagged 9 of 11
truth-failed reported successes, and flagged 2 goals that passed. It is a
useful warning, not a guarantee.

## Reproduce

```bash
docs/status/evidence/v9-gazebo-isaac-faults-2026-12-01/run_round.sh
docs/status/evidence/v9-gazebo-isaac-faults-2026-12-01/run_gyro.sh
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-gazebo-isaac-faults-20261201`, with hashes in
`runtime-sha256.txt`.
