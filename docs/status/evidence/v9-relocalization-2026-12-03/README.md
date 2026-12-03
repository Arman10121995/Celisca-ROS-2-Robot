# V9: the health monitor relocalizes AMCL (December 3, 2026)

**Status: implemented, experimental, opt-in. With
`localization_relocalize:=true`, the gyro bias passes 6/6 (it was 2/6),
clean runs are unchanged at 6/6, and phantom-near rises from 0/6 to 2/6.**
No relocalization made the estimate worse in truth.

The [health monitor](../v9-localization-health-2026-12-01/README.md) flagged
9 of 11 goals that Nav2 reported reached while truth disagreed, but it only
reported. This round makes it act.

## What it does

`localization_relocalize:=true` (it implies `localization_health:=true`)
lets `localization_health` correct AMCL:
1. **Trigger.** The 2 s health score has been below 0.6 for 1 s. Attempts
   are at least 2 s apart.
2. **Search.** `relocalize()` searches 1 m around the estimate at every
   heading (0.1 m and 5° coarse steps, then the correlative matcher's fine
   search) for the pose where the scan best fits the map. One search takes
   about 0.17 s.
3. **Accept.** The pose's match fraction must be at least 0.8 and beat the
   estimate's by 0.25.
4. **Shift gate.** The pose may move the estimate at most 0.3 m plus 0.3 ×
   the distance travelled since the last healthy score. An estimate drifts
   as the robot moves; a faulted scan collapses the score at once.
5. **Correct.** An accepted pose goes to AMCL on `/initialpose` (σ 0.05 m,
   3°), stamped at the scan.

The published health state then carries `relocalization` (attempts,
accepted, the last attempt's report and the accepted corrections). The
mission checker records it with each goal result.

## Offline check (recorded scans)

`scripts/check_relocalization.py` ran the search on the six R7.3 nav_maze
bags (Gazebo and MuJoCo, one scan per second). For each scan it started
from the truth pose and from known wrong poses. A result counts as correct
within 0.15 m and 5° of truth. These numbers are before the shift gate,
which does not apply offline.

| Start | Scans | Accepted | Correct | Wrong |
|---|---|---|---|---|
| truth | 791 | **0** | — | — |
| 0.3 m off | 791 | 503 | 503 | 0 |
| 0.6 m off | 791 | 769 | 769 | 0 |
| 1.0 m off | 791 | 783 | 783 | 0 |
| 20° off | 791 | 791 | 791 | 0 |
| 45° off | 791 | 791 | 791 | 0 |
| 90° off | 791 | 791 | 791 | 0 |
| 0.5 m and 45° off | 791 | 791 | 791 | 0 |

From truth it never moved the estimate. At 0.3 m off the estimate often
still fits well enough that no pose is clearly better (`relocalization.json`).

## Live round

The Bumperbot `nav_obstacle` mission (detour, cancel, resume A,
near-obstacle goal B), judged by truth, goal seeds 1–3. The fault files are
the 12-01 gyro-bias (0.1 rad/s from 20 to 60 s, EKF on wheel odometry) and
the 11-28 phantom-near (ranges 0.6 m short from 20 to 50 s).

| Backend | Condition | Missions passed | Earlier, without relocalization | Relocalizations accepted / attempted |
|---|---|---|---|---|
| PyBullet | clean (wheel odometry) | 3/3 | 3/3 ([12-01](../v9-pybullet-faults-2026-12-01/README.md)) | 0 / 0 |
| PyBullet | gyro-bias | **3/3** | 1/3 ([12-01](../v9-localization-health-2026-12-01/README.md)) | 3, 6, 5 / same |
| PyBullet | phantom-near | 0/3 | 0/3 ([12-01](../v9-localization-health-2026-12-01/README.md)) | 1 / 14–15 each |
| MuJoCo | clean (wheel odometry) | 3/3 | 3/3 ([12-01](../v9-odom-imu-faults-2026-12-01/README.md)) | 0 / 0 |
| MuJoCo | gyro-bias | **3/3** | 1/3 ([12-01](../v9-odom-imu-faults-2026-12-01/README.md)) | 3, 6, 6 / same |
| MuJoCo | phantom-near | **2/3** | 0/3 ([11-28](../v9-harder-faults-2026-11-28/README.md)) | 1, 1, 0 / 16, 16, 8 |

- **Gyro bias.** The bias turns the estimate about 6°/s. Each correction
  removed 10–23° of heading error, so every goal ended within 0.16 m and
  8.3° of truth. Without relocalization, two of three seeds per backend
  failed, including the 7.05 m (MuJoCo) and 89° (PyBullet) reported
  successes.
- **Phantom-near.** During the fault the scan is wrong and the estimate is
  right, so the gate refused every attempt: 8–15 per run. Once the fault
  ended at 50 s, one correction per run fixed the 0.6–1.1 m error that AMCL
  had picked up from the faulted scan, to 0.02–0.08 m (table below).
  - On MuJoCo seeds 1 and 2 this came while resume A was still running, so
    the mission passed.
  - Elsewhere resume A had already aborted during the fault, as it did
    without relocalization.
  - On PyBullet seed 1, Nav2 had reported goal B reached on the corrupted
    estimate shortly before the correction. That goal stands at 0.61 m off.
- **Clean.** No run degraded and none attempted a relocalization.

### Every correction judged by truth

`check_corrections.py` reads each run's TF bag. Each step in AMCL's
map→odom transform larger than 0.2 m or 5° is listed with the estimate's
error before and after it (`corrections.json`, 46 steps). Steps include
AMCL's own, so a step is not always a relocalization.
- **Clean runs:** no step.
- **Gyro runs:** 34 steps. 32 reduced the heading error, from 10–23° to
  0.1–10°. One traded 0.054 m for 5° of heading; one changed neither.
- **Phantom runs:** 12 steps.
  - Every step after 50 s took 0.58–1.13 m off truth to 0.02–0.08 m.
  - Three steps made the estimate worse: PyBullet seed 1 at 30.6 s, and
    MuJoCo seed 3 at 35.2 and 36.6 s. All three fell inside the fault
    window. In those runs the relocalizer accepted nothing in that window
    (MuJoCo seed 3 accepted nothing at all; PyBullet seed 1 accepted once,
    at 50.15 s). These were AMCL following the faulted scan.

## Variants kept

- **`period-5s/`.** The first trigger timing (after 2 s degraded, attempts
  5 s apart): PyBullet gyro-bias seed 1 failed. Resume A ended 0.02 m off
  but 15.4° off heading, against a 15° limit. About 16° built up between
  corrections. The timing is now 1 s and 2 s.
- **`no-shift-gate/`.** Before the shift gate, PyBullet phantom-near seed 1
  moved a good estimate 0.73 m off truth to where the shortened scan fitted
  (match 0.01 → 0.82). Goal B then aborted 2.9 m away. That run led to the
  gate.
  - The other runs in that folder are clean seed 1 (pass) and gyro-bias
    seed 1 (pass).
  - Gyro-bias seed 2 there was interrupted by the stop and is not a result.

## Limits

- Two backends, one map and three seeds per cell. Gazebo and Isaac are not
  run.
- The gate trades away some recoveries: a large error that appears without
  travel (a kidnapped robot) is not corrected until the robot has moved.
- The search covers 1 m. The 7–9 m errors seen without relocalization
  happen only if nothing corrects the drift earlier.
- In nav_obstacle's repeating structure, a scan can fit a wrong pose (one
  12-01 miss). The accept margins and the gate limit the damage, but they do
  not rule it out.
- The default stays off until more backends and maps are measured.

## Reproduce

```bash
python3 scripts/check_relocalization.py --map nav_maze --out <dir> robot_lab_runtime/claude-r73-live-{gazebo,mujoco}/*.bag
docs/status/evidence/v9-relocalization-2026-12-03/run_round.sh
python3 docs/status/evidence/v9-relocalization-2026-12-03/check_corrections.py robot_lab_runtime/v9-relocalization-20261203
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-relocalization-20261203`, and their hashes are in
`runtime-sha256.txt`.
