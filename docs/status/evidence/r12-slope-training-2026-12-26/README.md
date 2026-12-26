# Hill policies for the four-legged robots (R12)

Most failing cells in the support matrix are legged robots on hills. The
planner reaches the goals, but the walking policies follow slow, sideways and
turning commands badly, so the robot stops short or cannot face the goal. This
folder measures that and trains replacements.

**State on December 26, 2026:** nothing is adopted yet. The second B2 run (r2)
follows forward and turning commands much better than the deployed policy, but
stands still when told to go backward, which the deployed policy can do. Hill
missions with r2 and a third B2 run are queued. The first B2 run is worse than
the deployed policy, and the first A1 run learned to stand still. New A1, Go2
and G1 runs with less added noise are queued.

## Measurement

`slope_tracking.py` runs each policy through the deployment code on the
trainer's hills: 24 starts per command, 6 s each, no noise. The table gives the
median share of the commanded speed that the robot achieved, on level ground /
on hills up to 25°. 1.00 is perfect.

| Command | B2 deployed | B2 r1 | B2 r1 at 450 | B2 r2 | A1 deployed | A1 r1 |
|---|---|---|---|---|---|---|
| Forward 0.4 m/s | 0.37 / 0.40 | 1.48 / 1.09 | 0.00 / 0.01 | 0.81 / 0.87 | 0.91 / 0.90 | 0.10 / 0.07 |
| Forward 0.2 m/s | 0.00 / 0.00 | 2.17 / 0.96 | 0.00 / 0.01 | 0.01 / 0.02 | 0.88 / 0.84 | 0.00 / 0.01 |
| Forward 0.4 m/s with left turn 0.4 rad/s | 0.79 / 0.75 | 1.23 / 0.99 | 0.49 / 0.54 | 0.78 / 0.82 | | |
| Backward 0.3 m/s | 0.70 / 0.72 | 0.00 / 0.00 | 0.68 / 0.63 | 0.00 / 0.00 | 0.56 / 0.59 | 0.00 / 0.00 |
| Sideways 0.2 m/s | 0.01 / 0.01 | 0.07 / 0.03 | 0.00 / 0.01 | 0.00 / 0.00 | 0.22 / 0.24 | 0.00 / 0.00 |
| Turn left 0.5 rad/s | 0.66 / 0.67 | 0.74 / 0.74 | 0.66 / 0.64 | 0.71 / 0.75 | 0.02 / 0.02 | 0.41 / 0.42 |
| Turn left 0.8 rad/s | 0.84 / 0.81 | 0.83 / 0.85 | 0.83 / 0.82 | 0.88 / 0.88 | | |
| Turn right 0.5 rad/s | 0.59 / 0.58 | 0.04 / 0.05 | 0.01 / 0.01 | 0.85 / 0.83 | 0.35 / 0.36 | 0.94 / 0.88 |
| Falls, all 9 commands (of 216) | 0 / 0 | 1 / 6 | 0 / 0 | 0 / 3 | 0 / 0 | 4 / 12 |

The deployed B2 policy ignores 0.2 m/s and sideways commands. The deployed A1
policy barely turns left at 0.5 rad/s.

## Why the first runs failed

### B2 r1

`run_training.sh b2` started from the deployed policy and ran 1500 iterations.
The trainer's own speed error was lowest near iteration 450. After that the
random noise that training adds to each action grew steadily, from 0.36 to 0.65,
and tracking got worse. The B2 uses a small motor-torque penalty, so little held the noise back
against the trainer's entropy bonus.

`run_training_b2_r2.sh` continues from iteration 450 with a tenth of that bonus.
It also measures the iteration-450 policy.

That measurement corrects an earlier version of this file, which called
iteration 450 the best policy. Without the training noise it stands still at
0.2 and 0.4 m/s forward. The noise had kept the robot moving during training
and hid this from the trainer's error figure. Only `slope_tracking.py`, which
runs without noise, shows it.

### B2 r2

The smaller bonus did what it was meant to do. Over 1,500 iterations the noise
shrank from 0.37 to 0.28 and the reward held, while in r1 the noise grew and the
tracking got worse from the same iteration on. So the entropy bonus was the
cause on the B2. It is one run with one seed.

Navigation drives the B2 forward at 0.4 to 0.5 m/s and turns it at up to
0.8 rad/s, and r2 is better than the deployed policy at both. It also fell 3
times in 216 starts on 25° hills, where the deployed policy never fell.

It still stands still for backward, sideways and 0.2 m/s commands. The
suspected reason is the training noise: while it shakes the robot, a slow
command is followed, so the trainer never sees the standing. `noise_tracking.py`
tests this by running r2 with its own noise switched on and off.
`run_training_b2_r3.sh` then continues from r2 with a quarter of the robots on
0.4 times the noise (`--quiet-share 0.25`) and with left/right mirrored samples.

`run_hill_missions.sh` runs r2 and the deployed policy to the same goals. The
missions show whether better tracking fixes the failing hill cells. Whatever
they show, r2 will not become the default while it cannot walk backward: Nav2
backs the robot away from obstacles when it is stuck.

### A1 r1

`run_training_a1_g1.sh a1` started from random weights. The robot never lifted
its feet for a step, and the hills stayed at the easiest level for all 2,510
iterations. It was stopped there, 490 iterations early. The likely cause is the
strict speed reward, which pays almost nothing until a robot already walks near
the commanded speed. That reward suits a policy that can walk already.

The Go2's rough-terrain network (`go2_rough_r1`) walks the A1 without any
training, because both robots have the same observations and actions. With 8
starts per command it reached these shares on level ground / 15° hills:
forward 0.45 / 0.48, backward 0.89 / 0.31, sideways 0.74 / 0.32, left turn
0.41 / 0.58, right turn 0.55 / 0.54, with 3 / 11 falls in 72. The next A1 run
starts from it.

### The same pattern in older runs

The noise also grew in about 15 earlier runs in `robot_lab_runtime/training`. In
seven of them the reward fell over the same iterations: ANYmal r1, Barkour vB
r2, Berkeley Humanoid Lite r1 and Go2 stairs r2, r3, r4 and r6. In the others,
such as Go2 stairs r1 and r5 and the first three OP3 runs, the reward held or
rose. In the runs whose policies walk well on flat or rough ground the noise
shrank. This is a pattern, not a proof: the stairs also got steeper during
those runs. B2 r2 confirms the cause for the B2 only.

## Files

- `run_training.sh`: B2 r1. Its Go2 part was replaced before it ran.
  `run_training_a1_g1.sh`: A1 r1. Its G1 part was replaced too, because
  the policy it would start from falls on about half of its 15° starts.
- `run_training_b2_r2.sh`, `run_training_b2_r3.sh`: second and third B2 run.
- `noise_tracking.py`: the same measurement with the training noise on and off.
- `run_training_low_entropy.sh`: A1 r2 and Go2 r1 from `go2_rough_r1`, and G1
  r1 from scratch with the looser default speed reward.
- `run_hill_missions.sh`: saved-map hill missions, only for a policy that beats
  the deployed one in the table above at the commands navigation sends.
- `<robot>-deployed.json`, `<robot>-r1.json`: the measurements, with logs.
- `a1-go2-network.json`: the Go2 network on the A1.
