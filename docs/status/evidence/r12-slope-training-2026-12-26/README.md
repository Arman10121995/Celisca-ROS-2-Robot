# Hill policies for the four-legged robots (R12)

Most failing cells in the support matrix are legged robots on hills. The
planner reaches the goals, but the walking policies follow slow, sideways and
turning commands badly, so the robot stops short or cannot face the goal. This
folder measures that and trains replacements.

**State on December 26, 2026:** the first B2 run is worse than the deployed
policy and is **not adopted**. A second B2 run, the A1 run and the Go2 run are
training or queued.

## Measurement

`slope_tracking.py` runs each policy through the deployment code on the
trainer's hills: 24 starts per command, 6 s each, no noise. The table gives the
median share of the commanded speed that the robot achieved, on level ground /
on hills up to 25°. 1.00 is perfect.

| Command | B2 deployed | B2 r1 | A1 deployed |
|---|---|---|---|
| Forward 0.4 m/s | 0.37 / 0.40 | 1.48 / 1.09 | 0.91 / 0.90 |
| Forward 0.2 m/s | 0.00 / 0.00 | 2.17 / 0.96 | 0.88 / 0.84 |
| Backward 0.3 m/s | 0.70 / 0.72 | 0.00 / 0.00 | 0.56 / 0.59 |
| Sideways 0.2 m/s | 0.01 / 0.01 | 0.07 / 0.03 | 0.22 / 0.24 |
| Turn left 0.5 rad/s | 0.66 / 0.67 | 0.74 / 0.74 | 0.02 / 0.02 |
| Turn right 0.5 rad/s | 0.59 / 0.58 | 0.04 / 0.05 | 0.35 / 0.36 |
| Falls, all 9 commands (of 216) | 0 / 0 | 1 / 6 | 0 / 0 |

The deployed B2 policy ignores 0.2 m/s and sideways commands. The deployed A1
policy barely turns left at 0.5 rad/s.

## Why B2 r1 failed

`run_training.sh b2` started from the deployed policy and ran 1500 iterations.
It followed commands best near iteration 450. After that the random noise that
training adds to each action grew steadily, from 0.36 to 0.65, and tracking got
worse. The B2 uses a small motor-torque penalty, so little held the noise back
against the trainer's entropy bonus.

`run_training_b2_r2.sh` continues from iteration 450 with a tenth of that bonus.
It also measures the iteration-450 policy.

## Files

- `run_training.sh`: B2 r1 and Go2 r1. `run_training_a1_g1.sh`: A1 from
  scratch. The G1 run is not queued: the policy it would start from falls on
  about half of its 15° starts.
- `run_training_b2_r2.sh`: second B2 run.
- `run_hill_missions.sh`: saved-map hill missions, only for a policy that beats
  the deployed one in the table above.
- `<robot>-deployed.json`, `<robot>-r1.json`: the measurements, with logs.
