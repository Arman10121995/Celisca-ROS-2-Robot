# V9: odometry and IMU faults (December 1, 2026)

**Status: implemented, experimental. A gyro bias broke localization; wheel
odometry faults did not.** The protocol matches the
[November 28 scan round](../v9-harder-faults-2026-11-28/README.md):
- Bumperbot's `nav_obstacle` mission on MuJoCo (detour, cancel, resume A,
  near-obstacle goal B), judged by truth;
- goal seeds 1–3, clean plus three faults, one physics-lock hold per run;
- revision 971ed6f7 plus the relay QoS fix below.

Every run here uses `odometry_source:=wheels`. The EKF then fuses
`wheel_odometry` (from the measured joint states) with the IMU, instead
of the simulator's exact `/odom/ground_truth`. The relay refuses truth
topics, and the judge reads that topic.

| Condition | Fault (simulation time 20–60 s) | Missions passed | Resume A time (wall) | Recovery behaviours |
|---|---|---|---|---|
| clean | — | **3/3** | 23.7, 26.6, 26.6 s | 0, 0, 0 |
| gyro-bias | IMU angular velocity +0.1 rad/s on each axis | 1/3 | 18.5 s, abort, abort | 0, 3, 3 |
| wheel-bias | wheel-odometry linear velocity +0.1 m/s on each axis | **3/3** | 49.8, 66.8, 78.2 s | 0, 0, 3 |
| wheel-dropout | 90 % of wheel-odometry messages dropped | **3/3** | 22.9, 26.6, 29.8 s | 0, 0, 0 |

Values are listed for seeds 1, 2 and 3. Recovery behaviours count the spin,
back-up and wait actions in each launch log.

## What happened

- **Gyro bias: localization failed on two of three seeds.**
  - **Seed 2:** resume A reached 0.154 m from the goal and the estimate
    agreed with truth. The robot never settled on the goal heading (163°
    off). Its heading travel over the whole mission was 19.3 rad, against
    6–10 rad clean. The goal ended with "Failed to make progress" after
    three recoveries.
  - **Seed 3:** the yaw estimate ended 86° from truth (117° against 30°).
    Resume A aborted 0.73 m off. Nav2 then reported goal B **succeeded**:
    0.077 m off in its own estimate, but 7.05 m off in truth. AMCL did not
    recover the heading after the fault window. No earlier V9 run
    reported success this far from the goal.
  - **Seed 1** passed. Resume A ended 14° off the goal heading in truth.
- **Wheel bias: passed, at a cost of 26–52 s.** A phantom 0.1 m/s forward
  and sideways velocity slowed every resume A to 50–78 s, against 24–27 s
  clean. Seed 3 needed three recoveries. All ends stayed within 0.14 m.
- **Wheel dropout: no measurable effect.** With one wheel message in ten,
  the EKF still had the IMU, and the run matched the clean one.

The EKF fuses the gyro's yaw rate, and AMCL corrects map→odom from the
scan. A constant 0.1 rad/s bias integrates to 4 rad over the 40 s window.
The EKF also fuses the wheels' yaw rate, so its own yaw error is smaller.
On two seeds AMCL did not absorb it before the goals were judged.

## Relay fix found by this round

The relay published its output best-effort. The IMU republisher, which feeds
the EKF, subscribes reliably, so it received nothing: the first gyro-bias
run was in effect an IMU blackout (launch log: "incompatible QoS").
- The relay now publishes reliable, which both kinds of subscriber accept.
  A live probe received 1509 of its messages, with no warning.
- The scan rounds of November 22 and 28 logged no incompatible-QoS warning,
  because their scan consumers subscribe best-effort.
- The invalid IMU-blackout run passed (0.101 / 0.088 m) and is kept in
  `before-qos-fix/`.
- An interrupted wheel-bias run is on SSD only.

## Remaining

- Recovery from a mislocalized "success" (seed 3): a localization health
  check, or a relocalization recovery.
- Other backends, and more seeds.

## Reproduce

```bash
docs/status/evidence/v9-odom-imu-faults-2026-12-01/run_round.sh
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-odom-imu-faults-20261201`, and their hashes are in
`runtime-sha256.txt`. Each relay's per-message trace is under
`robot_lab_runtime/sensor_faults/`.
