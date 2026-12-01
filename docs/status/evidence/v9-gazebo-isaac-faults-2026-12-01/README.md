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

## Reproduce

```bash
docs/status/evidence/v9-gazebo-isaac-faults-2026-12-01/run_round.sh
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-gazebo-isaac-faults-20261201`, with hashes in
`runtime-sha256.txt`.
