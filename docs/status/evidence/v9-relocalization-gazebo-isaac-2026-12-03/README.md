# V9: relocalization on Gazebo and Isaac, and the Isaac wheel strata (December 3, 2026)

**Status: implemented, experimental. With `localization_relocalize:=true`,
the gyro bias passed Gazebo 2/3 (was 0/3) and Isaac 2/3 (was 1/3). Clean
runs stayed 6/6 with no attempt. The Isaac wheel strata passed 6/6.** Over
all four backends the gyro bias now passes 10/12 with relocalization,
against 3/12 without. A later MuJoCo rerun of seed 1 with the fixed node
failed, by 1.3° of heading (below).

The round also found and fixed a health-node bug: on Isaac under the gyro
fault, the node had judged no scan at all.

The protocol is the [PyBullet/MuJoCo relocalization round](../v9-relocalization-2026-12-03/README.md):
- the Bumperbot `nav_obstacle` mission, judged by truth (goals within the
  checker's distance and 15° heading limits), goal seeds 1–3;
- the 12-01 gyro bias, 0.1 rad/s from 20 to 60 s;
- Gazebo's EKF uses its wheel controller's odometry; Isaac uses
  `odometry_source:=wheels`.

## Results

| Backend | Condition | Missions passed | Without relocalization (12-01) | Relocalizations accepted |
|---|---|---|---|---|
| Gazebo | clean | 3/3 | 3/3 | 0, 0, 0 |
| Gazebo | gyro-bias | **2/3** | 0/3 | 6, 3, 1 |
| Isaac | clean (wheel odometry) | 3/3 | 3/3 | 0, 0, 0 |
| Isaac | gyro-bias, after the lookup fix (`lookup-fix/`) | **2/3** | 1/3 | 3, 7, 6 |
| Isaac | gyro-bias, before the fix (main folder) | 1/3 | 1/3 | none judged in seeds 1–2; 1 in seed 3 |
| Isaac | wheel-bias (health only) | **3/3** | — | — |
| Isaac | wheel-dropout (health only) | **3/3** | — | — |

The 12-01 baselines are in the [Gazebo/Isaac fault round](../v9-gazebo-isaac-faults-2026-12-01/README.md).

- **Gazebo gyro-bias.**
  - Seed 2 failed: resume A ended in "Failed to make progress", 31° off
    heading. Only three corrections came, 10–20 s apart (16°, 30° and 34°
    of turn). Gazebo's score stayed above 0.6 longer while the heading
    drifted.
  - Seeds 1 and 3 ended within 0.12 m and 1.4°.
- **Isaac gyro-bias after the fix.** Every goal ended within 0.16 m. The
  resume A headings were 14.5°, 15.8° and 12.8° off. Seed 2 failed the
  15° limit by 0.8°. On 12-01, without relocalization, Isaac had a 10 m
  abort and headings 38–43° off.
- **Isaac wheel faults.** Wheel-bias cost resume A 70–81 s (clean 26–31 s),
  and wheel-dropout had no clear effect. The wheel strata have now run on
  all four backends.

## The health-node bug (fixed)

In Isaac gyro seeds 1 and 2, `/localization/health` published nothing, so
the relocalization never acted. A diagnostic run (`lookup-wait/debug/`)
logged why. The EKF's `odom → base_footprint` transform trailed every scan
by 33–50 ms, so each lookup at the scan's stamp failed ("extrapolation into
the future"). The node had returned silently.

- **First try** (`lookup-wait/`): wait up to 0.15 s for the transform. Most
  lookups still failed under the Isaac load. One correction landed, and
  seed 1 ended 16.5° off. Seed 2 (25° off) was stopped during cleanup.
- **Fix:** the node keeps the last 30 scans and judges the newest one whose
  estimate is already known. It now logs, at most every 10 s, why scans go
  unjudged.
- **Sanity check** (`lookup-fix/mujoco_gyro-bias_seed1.json`): on MuJoCo the
  fixed node judged scans and made three corrections. That mission failed:
  resume A ended 16.3° off (the same seed ended 3.2° off earlier today).
  - Corrections start only after the score falls below 0.6, at about
    12–15° of heading error.
  - A goal that lands just before the next correction can exceed 15°.
  - Near the limit, timing decides pass or fail.

## Limits

- Three seeds per cell, one map.
- Relocalization corrects only after the score has fallen below 0.6, which
  limits how small the heading error at a goal can be.

## Reproduce

```bash
docs/status/evidence/v9-relocalization-gazebo-isaac-2026-12-03/run_round.sh
docs/status/evidence/v9-relocalization-gazebo-isaac-2026-12-03/run_isaac_lookup_fix.sh
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-relocalization-gazebo-isaac-20261203`, and their
hashes are in `runtime-sha256.txt`.
