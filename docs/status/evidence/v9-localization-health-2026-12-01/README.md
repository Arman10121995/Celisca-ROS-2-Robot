# V9: a localization health monitor (December 1, 2026)

**Status: implemented, experimental. Live on PyBullet it flagged all 3
successes that were wrong in truth, and none of the 6 clean goals.** In the
fault rounds, Nav2 reported goals reached while truth disagreed: 7.05 m off
on MuJoCo, and 0.84 m, 0.63 m and 89° off on PyBullet. The opt-in AMCL
random-particle recovery did not prevent this.

## The monitor

`robot_lab_algorithms/localization_health.py`:
- At the map-frame estimate (TF `map → base_footprint` at the scan time),
  it measures the fraction of valid scan beams whose endpoint lies within
  0.15 m of an occupied map cell.
- It averages that fraction over 2 s and reports `healthy` when the average
  is at least 0.6.
- It uses no truth. It reports and does not correct: a faulted scan also
  scores low, and the score cannot say which side is wrong.

Running it:
- `localization_health:=true` on `simulated_robot.launch.py` starts it
  beside AMCL. It publishes JSON on `/localization/health`. The default is
  off.
- `scripts/sim_nav_mission.py` records the latest state with each goal's
  Nav2 result, as `localization_health_at_result`. The record is never
  used to judge.

Tests: `test_localization_health.py`.

## Calibration (`calibration.json`)

`scripts/calibrate_localization_health.py` replays the six October R7.3
nav_maze bags, three from Gazebo and three from MuJoCo, at 5 scans/s.
That is 2755 scans. It scores each scan at the truth pose and at the truth
pose plus a known error.

| Pose | p5 | median | Flagged at 0.6, per scan |
|---|---|---|---|
| truth | 0.994 | 1.000 | 0 % |
| 0.2 m off | 0.597 | 0.911 | 5 % |
| 0.3 m off | 0.461 | 0.711 | 20 % |
| 0.5 m off | 0.164 | 0.386 | 87 % |
| 1.0 m off | 0.025 | 0.136 | 97 % |
| 10° off | 0.450 | 0.643 | 38 % |
| 20° off | 0.250 | 0.397 | 90 % |
| 45° off | 0.150 | 0.209 | 100 % |
| 90° off | 0.056 | 0.167 | 94 % |

The default threshold, 0.6, flags no truth-pose scan. The 2 s window
smooths single scans.

## Live round on PyBullet (revision 8c519cf8 plus this change)

Bumperbot `nav_obstacle` ran with `localization_health:=true` on goal seeds
1–3, under three conditions:
- clean;
- phantom-near, the November 28 scan fault;
- gyro-bias, the December 1 IMU fault, with wheel odometry.

The judge uses truth: 0.30 m and 15°.

| Goal Nav2 reported reached | Truth | Estimate vs truth | Health score | Flag |
|---|---|---|---|---|
| clean seeds 1–3, A and B (6 goals) | pass | — | 0.968–1.0 | healthy |
| phantom-near seed 1, B | pass (0.266 m) | 0.264 m | 0.757 | healthy |
| phantom-near seed 3, B | pass | — | 0.998 | healthy |
| gyro-bias seed 1, A | pass (10.4°) | 11.3° yaw | 0.528 | **degraded** |
| gyro-bias seed 1, B | pass | — | 0.98 | healthy |
| gyro-bias seed 2, A | **fail** (99.4°) | — | 0.371 | **degraded** |
| gyro-bias seed 2, B | **fail** (8.94 m) | 8.87 m, 98° | 0.431 | **degraded** |
| gyro-bias seed 3, A | **fail** (21.3°) | 20.2° yaw | 0.396 | **degraded** |
| gyro-bias seed 3, B | pass | — | 0.997 | healthy |

- **Every reported success that failed in truth was flagged: 3 of 3.**
- **No clean goal was flagged.**
- **One flag fell on a goal that passed.** Gyro-bias seed 1 goal A was
  11.3° off in its estimate, a real localization error below the
  mission's 15° limit.
- **Phantom-near seed 1 goal B was not flagged.** It passed in truth at
  0.27 m, an offset the calibration also scores mostly healthy (20 %
  flagged at 0.3 m).

Mission results in this round: clean 3/3, phantom-near 0/3, gyro-bias 1/3.
These match the earlier PyBullet round, so the monitor did not change the
stack's behaviour.

## Remaining

- Acting on the flag: refusing or re-verifying a goal reported reached
  while degraded, and a relocalization recovery.
- Other backends and maps; the calibration covers nav_maze only.

## Reproduce

```bash
python3 scripts/calibrate_localization_health.py --map nav_maze --out <dir> robot_lab_runtime/claude-r73-live-{gazebo,mujoco}/*.bag
docs/status/evidence/v9-localization-health-2026-12-01/run_round.sh
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-localization-health-20261201`, with hashes in
`runtime-sha256.txt`.
