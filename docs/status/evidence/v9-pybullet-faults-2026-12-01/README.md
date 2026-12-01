# V9 on PyBullet: scan, odometry and IMU faults (December 1, 2026)

**Status: implemented, experimental. PyBullet reproduces the MuJoCo pattern,
with three more successes reported at the wrong place.** Both MuJoCo
protocols ran unchanged on PyBullet, at revision 8db377f5:
- the [November 28 scan strata](../v9-harder-faults-2026-11-28/README.md),
  with the EKF on the default odometry;
- the [December 1 odometry/IMU strata](../v9-odom-imu-faults-2026-12-01/README.md),
  with `odometry_source:=wheels`.

Both use Bumperbot `nav_obstacle`, goal seeds 1–3, the same fault files,
truth judging and one lock hold per run. No run logged an
incompatible-QoS warning.

| Condition | PyBullet | MuJoCo | PyBullet recoveries |
|---|---|---|---|
| clean | **3/3** | 3/3 | 0, 0, 0 |
| phantom-near (ranges 0.6 m short, 20–50 s) | 0/3 | 0/3 | 0, 6, 3 |
| scan-delay (1 s, 20–60 s) | **3/3** | 3/3 | 0, 0, 0 |
| near-outliers (10 % at 30 %, 20–60 s) | **3/3** | 2/3 | 0, 0, 0 |
| clean, wheel odometry | **3/3** | 3/3 | 0, 0, 0 |
| gyro-bias (+0.1 rad/s, 20–60 s) | 1/3 | 1/3 | 0, 3, 0 |
| wheel-bias (+0.1 m/s, 20–60 s) | 2/3 | 3/3 | 6, 0, 0 |
| wheel-dropout (90 %, 20–60 s) | **3/3** | 3/3 | 0, 0, 0 |

Recoveries count the spin, back-up and wait actions in each launch log, for
seeds 1, 2 and 3.

## Differences from MuJoCo

- **Scan delay and near outliers caused no recoveries on PyBullet.**
  Outliers slowed seed 1's resume A to 47 s, against 27 s clean.
- **Phantom-near: Nav2 reported both goals reached on seed 1, 0.84 and
  0.63 m off in truth.** The estimates (−5.17, −3.86) and (−7.90, −2.96)
  sat about 0.6–0.8 m from truth with headings that agreed. AMCL had
  settled on a shifted pose during the fault and kept it after the fault
  window. Seeds 2 and 3 aborted resume A, after six and three recoveries.
- **Gyro bias: one heading loss and one false success.**
  - Seed 2 never settled on the goal heading (37° off) and aborted after
    three recoveries, as on MuJoCo.
  - On seed 3, Nav2 reported resume A reached 0.011 m from the goal. The
    yaw estimate was 41.5° and the truth −47.4°, so the robot was 89° off
    heading in a place it had right.
  - Seed 1 passed, 12° and 9° off heading.
- **Wheel bias: seed 1 was mislocalized by 0.57 m.** Resume A aborted, and
  goal B aborted after "Starting point in lethal space" four times. The
  other two seeds passed at 73 s against 26–31 s clean, so the bias still
  costs about 40 s.
- **Wheel dropout** had no measurable effect, as on MuJoCo.

## What both backends show

Across the two backends, Nav2 reported success at four goals in three runs
where truth disagreed:
- MuJoCo gyro-bias seed 3: 7.05 m off;
- PyBullet phantom-near seed 1, both goals: 0.84 and 0.63 m;
- PyBullet gyro-bias seed 3: 89° off heading.

The opt-in AMCL random-particle recovery did not fix the MuJoCo case
([round](../v9-amcl-recovery-2026-12-01/README.md)). A localization health
check is the open item.

## Reproduce

```bash
docs/status/evidence/v9-pybullet-faults-2026-12-01/run_round.sh
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-pybullet-faults-20261201`, with hashes in
`runtime-sha256.txt`.
