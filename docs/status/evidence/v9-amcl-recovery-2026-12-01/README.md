# V9: AMCL random-particle recovery under the gyro bias (December 1, 2026)

**Status: implemented, experimental, and not adopted. With recovery on, the
gyro-bias missions passed 0 of 3, against 1 of 3 without it.** The new
launch argument `amcl_recovery:=true` sets AMCL's `recovery_alpha_slow` and
`recovery_alpha_fast` to 0.001 and 0.1. AMCL then injects random particles
when the short-term scan likelihood falls below the long-term one. The
default stays off, as in Nav2.

The protocol is the
[odometry/IMU round](../v9-odom-imu-faults-2026-12-01/README.md): Bumperbot
`nav_obstacle` on MuJoCo with `odometry_source:=wheels`, seeds 1–3, judged
by truth. The fault is the same: +0.1 rad/s on the IMU's angular velocity,
20–60 s. `ros2 param get /amcl` confirmed the two values during the first
run.

| Condition | Recovery off (12-01 round) | Recovery on |
|---|---|---|
| clean | 3/3 | **3/3** (0.009–0.154 m) |
| gyro-bias | 1/3 | 0/3 |

## Gyro-bias runs with recovery on

- **Seed 1: missed by heading only.** Both goals ended within 0.149 m. Goal
  B ended 15.43° off in truth, and the mission's limit is 15°. Without
  recovery, the same seed passed at 10.2°.
- **Seed 2: the same failure as without recovery.** The estimate agreed
  with truth (0.3° apart). Resume A still did not settle on the goal
  heading and ended 73° off after three recoveries.
- **Seed 3: relocalized to the wrong place.**
  - At the end of resume A the robot was 0.29 m from the goal in truth, but
    its estimate put it 2.7 m away, with a yaw 129° off truth. The
    injected particles had converged on a wrong pose.
  - Goal B aborted 5.05 m off in truth, after "Starting point in lethal
    space" three times.
  - Without recovery, this seed reported a false success at 7.05 m. With
    recovery the goal aborted instead, but the robot was no better
    localized.

Random particles do not fix a heading error that a biased gyro keeps
feeding. A localization health check would need to see the conflict
between the gyro and the scan, or to reject the gyro. That remains open.

## Reproduce

```bash
docs/status/evidence/v9-amcl-recovery-2026-12-01/run_round.sh
```

Reports are here; logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-amcl-recovery-20261201`, and their hashes are in
`runtime-sha256.txt`.
