# V11: reset during a running Nav2 workload (December 1, 2026)

**Status: 6 of 6 resets restored the robot and invalidated the result, on
all four backends.** Each job is the coordinator's built-in Nav2 workload
from the [November 22 round](../v11-concurrency-2026-11-22/README.md):
Bumperbot, `mode:=nav`, `nav_obstacle`, wheel odometry, joystick off, two
goals. The runs used revision e70ba0df.

`reset_probe.py` drives `ConcurrentRunner` directly, as the GUI's
experiment queue does:
1. The coordinator launches the plant and the workload.
2. 20 s after the workload starts, the probe calls
   `ConcurrentRunner.reset(job)`. The coordinator stops the workload
   (SIGINT) and calls `/robot_lab/reset` on the job's own ROS domain.
3. A truth listener on that domain (`/odom/ground_truth`) records the pose
   at the reset request and after the reset response, until the
   coordinator ends the job.

| Case | Reset acknowledged | From spawn at reset | From spawn after reset | Yaw change | Result | Cleanup |
|---|---|---|---|---|---|---|
| MuJoCo 1 | yes, 1.38 s | 2.31 m | 0.000 m | 0.000 rad | invalidated | complete |
| MuJoCo 2 | yes, 1.38 s | 2.28 m | 0.000 m | 0.000 rad | invalidated | complete |
| PyBullet 1 | yes, 1.37 s | 1.08 m | 0.000 m | 0.000 rad | invalidated | complete |
| PyBullet 2 | yes, 1.38 s | 1.04 m | 0.000 m | 0.000 rad | invalidated | complete |
| Gazebo | yes, 1.56 s | 2.44 m | 0.000 m | 0.000 rad | invalidated | complete |
| Isaac | yes, 2.78 s | 1.42 m | 0.0006 m | 0.0009 rad | invalidated | complete |

- **Reset acknowledged:** each backend answered
  `success=True, "Simulation reset successfully"`.
- **From spawn after reset:** the first, last and largest distance from
  the spawn pose over the truth samples between the reset response and
  the end of the job.
- **Invalidated:** the job's mission result reads "A reset was requested
  during this workload; its result is invalidated". It is not reported as
  a pass or a failure.

## Limits

- **The post-reset window is short.** The coordinator ends a job once the
  reset has stopped its workload, so each plant ran for only 1.9–2.5 s
  after the response. The robot stayed at spawn for that time. Whether
  Nav2 would drive it again later was not observed.
- **Fleet resets were not run.** Shared-world sessions use
  `fleet_reset.py`, and native extension sessions refuse a reset.
- **The first probe recorded no truth.** Its listener started after the
  workload, and the run is kept as
  `v11-reset-during-workload-20261201-probe-no-truth`. Its reset was
  acknowledged and its result invalidated too.

## Reproduce

```bash
docs/status/evidence/v11-reset-during-workload-2026-12-01/run_round.sh
```

Reports are here; coordinator directories, logs and telemetry are on SSD
under `robot_lab_runtime/v11-reset-during-workload-20261201`. Their hashes
are in `runtime-sha256.txt`.
