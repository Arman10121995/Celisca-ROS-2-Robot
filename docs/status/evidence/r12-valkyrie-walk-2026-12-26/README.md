# A walking policy for Valkyrie (R3.6/R12, 2026-12-26)

NASA's Valkyrie (R5) is imported and its joints answer to lab servos while it hangs by the
pelvis ([joint control](../r36-valkyrie-2026-12-26/README.md)). It cannot walk. No walking
policy or walking configuration for it was found in the open, so the lab trainer gets a
template for it. **The first training learned to balance but not to follow commands. The
second stands still when told to and follows some commands, but not well enough to walk with.
A third GPU run also failed command tracking. There is no usable policy yet.**

## The template

`asset_val_description_valkyrie_sim` in `legged_templates.py`:

- **Moving joints.** The policy moves the 12 leg joints. The waist, neck, arms, hands and
  lidar are fixed in the training model, with the upper arms lowered to the sides. Their
  mass stays, so the robot still weighs 135.9 kg.
- **Contacts.** Only the two soles collide.
- **Gains.** They are not Valkyrie's own. Unitree publishes the training configuration of
  its H1 humanoid (`unitree_rl_gym`, commit `276801e4`, BSD-3-Clause). The template takes its standing pose,
  action scale and timing, and three times its stiffness and damping. Valkyrie weighs about
  2.8 times as much, and its legs are 5 % longer.
- **Effort limits.** They are the ones in Valkyrie's URDF, 190 to 350 N m.
- **Gait clock and rewards.** They are the OP3's, which learned to walk with them here. The
  clock runs at 1.1 Hz instead of 1.5.

## Checked before training

[`standing_pose.py`](standing_pose.py) puts the robot in a few poses and lets the servos
hold them without a policy.

| Hip, knee, ankle pitch (rad) | Centre of mass ahead of the sole centre | Stays up for |
| --- | ---: | ---: |
| −0.1, 0.3, −0.2 (used) | −3 mm | 1.5 s |
| −0.25, 0.5, −0.25 | −36 mm | 2.1 s |
| −0.3, 0.6, −0.3 | −35 mm | 2.1 s |

The robot falls in every pose, also with four times the gains. That is expected, because
stiff ankles alone do not balance a robot this tall. The policy has to. In the first 0.6 s the pose used needs at
most 79 N m, at the knee, out of 350.

## First run (r1): balances, ignores the command

[`run_training.sh`](run_training.sh) was set to train 2000 iterations of 512 robots on flat
ground. I stopped it at iteration 829 because it was getting worse. The result is in
[`evaluate-r1.json`](evaluate-r1.json), measured in the trainer, 10 s for each command:

| Command (forward, left, turn) | Measured |
| --- | --- |
| 0, 0, 0 | **1.33**, −0.16, 0.37 |
| 0.3, 0, 0 | **1.15**, −0.19, 0.44 |
| 0.6, 0, 0 | **1.18**, −0.22, 0.39 |
| −0.3, 0, 0 | −0.24, −0.01, −0.09 |
| 0, 0.2, 0 | **1.36**, −0.15, 0.41 |
| 0, −0.2, 0 | **−0.24**, −0.01, −0.07 |
| 0, 0, 0.5 | **1.14**, −0.19, 0.51 |
| 0, 0, −0.5 | −0.09, −0.00, −0.17 |
| 0.4, 0, 0.3 | **1.11**, −0.19, 0.48 |

It never fell in these 90 s. But it only knows two motions: forward at 1.1 to 1.4 m/s, and
slowly backward. It runs forward even when told to stand.

- **Learning to stay up worked.** Episodes grew from 1.3 s to about 12 of 20 s.
- **Following the command got worse.** The mean velocity error was 0.72 m/s at iteration 408
  and 1.11 m/s at the end.
- **Probable cause.** With the usual tolerance of 0.25, a robot that is 1.1 m/s off earns
  0.8 % of the tracking reward. Being slightly closer earns almost nothing more, so nothing
  pulls it back to the command. The action noise also grew, from 0.50 to 0.68.

## Second run (r2, then r3): stands on command, tracks badly

[`run_training_r2.sh`](run_training_r2.sh) continued from iteration 550, which already
balances and is less fast.

| Stage | Iterations | Tracking tolerance | Why |
| --- | ---: | ---: | --- |
| r2 | 1000 | 1.0 | the same 1.1 m/s error earns 30 %, so getting closer pays |
| r3 | 700 | 0.25 | makes slow commands count again |

Both stages use an entropy weight of 0.001 instead of 0.01, so the noise can shrink, and
learn from the left/right mirror image of the samples. Only samples the policy can learn
from are used; at the start that is 23 % of the mirrored ones
([why](../r12-slope-training-2026-12-26/README.md#why-the-mirrored-samples-did-not-help)).
A `policy_lab_valkyrie` robot is added only if
the policy walks.

Measured as before, 10 s for each command, averaged after the first second ([r2](evaluate-r2.json), [r3](evaluate-r3.json)):

| Command (forward, left, turn) | r2 | r3 |
| --- | --- | --- |
| 0, 0, 0 | −0.04, −0.01, −0.03 | 0.00, 0.00, −0.01 |
| 0.3, 0, 0 | 0.31, 0.04, **0.32** | 0.19, 0.03, 0.05 |
| 0.6, 0, 0 | **0.37**, 0.04, 0.19 | **0.19**, 0.02, 0.02 |
| −0.3, 0, 0 | −0.43, **−0.16**, −0.08 | **fell after 6.4 s** |
| 0, 0.2, 0 | **0.36**, 0.07, **0.26** | **0.20**, 0.34, 0.07 |
| 0, −0.2, 0 | **−0.51**, −0.18, −0.10 | 0.00, **0.00**, 0.01 |
| 0, 0, 0.5 | **0.23**, 0.02, 0.37 | **0.27**, 0.05, 0.58 |
| 0, 0, −0.5 | **−0.44**, **−0.19**, **−0.26** | **0.31**, **0.42**, **−0.26** |
| 0.4, 0, 0.3 | **0.22**, 0.01, 0.28 | **0.22**, 0.03, 0.29 |

Bold values miss the limits set for r4 below; r2 and r3 had none set beforehand.

- **The wider tolerance worked.** The robot no longer runs forward at 1.3 m/s when told to stand.
- **It is lopsided.** In r3 it turns left as told, but drifts at 0.5 m/s when it should turn right,
  and it does not step to the right at all.
- **The mirrored samples stop counting early.** The usable share falls from 27 % in the first
  iteration to 1.5 % after 50 iterations. From 150 iterations on to the end of r3 it stays below
  0.3 %, because the policy becomes lopsided faster than they correct it.
- **Following commands came late.** The checkpoints at iterations 650, 700 and 800 still ran
  forward at 0.5 to 1.8 m/s for almost every command.

## Third attempt (r4) on the GPU

[`run_training_gpu.sh`](run_training_gpu.sh) starts again from an untrained policy,
because r3 does not walk well enough.

- **More samples.** 2048 robots and 3000 iterations give 147 million samples. r1 had 10 million.
  A trial of six iterations took about 2.1 s each, without overflow or divergence.
- **Symmetric from the start.** An untrained policy has no preferred side, so all mirrored
  samples count. A mirror loss of 0.5 is added to keep it that way.
- **Tracking tolerance of 0.5**, between the two stages above.
- **Body height counts.** The template now has the H1 configuration's `base_height` weight of −10,
  added after r3 had ended, since every four-legged policy trained here without it crouches.

The policy counts as walking if all of this holds, fixed before the run:

| Measured | Limit |
| --- | --- |
| Falls in the nine 10 s commands above | none |
| Error of the forward and sideways speed, for each command | at most 0.15 m/s |
| Error of the turning speed, for each command | at most 0.2 rad/s |
| Falls in the body-height check (4 commands, 12 starts each) | none |
| Median body height there, walking and stopped | at least 0.9 of standing height |

## Decision after 3,000 iterations

Keep r4 unpublished. There were no falls in the [nine commands](evaluate-r4.json),
but seven missed the tracking tolerances. The robot backed up at 0.397 m/s on Stop
and reached just 0.342 m/s when asked for 0.6. The lowest median [height](body-height-r4.json)
was 99.6% of standing height. Balance alone cannot qualify this policy.

## r4's stored checkpoints

The last checkpoint of a run is not always its best. Sixteen stored ones went through the same nine
commands ([reports](r4-checkpoints), [`compare_checkpoints.py`](compare_checkpoints.py)). None passes:

| Iteration | Commands missed | Falls | Sum of all errors |
| ---: | ---: | ---: | ---: |
| 900 | 7 of 9 | 1 | 8.56 |
| 1050 | 7 | 0 | 2.90 |
| 1200 | 7 | 0 | 3.30 |
| 1350 | 6 | 0 | 3.12 |
| 1500 | 9 | 1 | 5.28 |
| 1650 | 9 | 0 | 6.84 |
| 1800 | 8 | 1 | 3.90 |
| 1950 | 8 | 0 | 3.00 |
| 2100 | 6 | 0 | 2.69 |
| 2250 | 6 | 0 | 2.41 |
| **2400** | **6** | **0** | **2.08** |
| 2550 | 7 | 0 | 4.13 |
| 2700 | 8 | 0 | 3.83 |
| 2850 | 6 | 0 | 3.07 |
| 2950 | 6 | 0 | 2.69 |
| 3000 | 7 | 0 | 2.86 |

Iteration 2400 stands still on command and walks forward without turning, but it hardly steps sideways
and turns at 0.28 rad/s instead of 0.5. Later checkpoints drift again, by up to 0.44 m/s when told to stand.
With a tolerance of 0.5, a robot drifting at 0.4 m/s still earns 73 % of the forward-speed reward.

## Fourth attempt (r5, then r6): closer to the commands

[`run_training_r5.sh`](run_training_r5.sh) continues from iteration 2400 of r4 in two stages of 1500
iterations. Compared with r4:

- **Narrower tolerance of the tracking rewards**, 0.25 in r5 and 0.1 in r6. At 0.1 the same drift of 0.4 m/s earns 20 %.
- **Less action noise.** The entropy weight is 0.001 instead of 0.003, and a quarter of the robots act with
  0.4 times the noise, because the finished policy walks without any.

The mirrored samples and the mirror loss stay. The final policy of r6 is judged by the limits set for r4
above, unchanged. If it misses them, no Valkyrie policy is added.

### Results (January 2)

Mean velocity over 9 s, forward / sideways (m/s) / turning (rad/s). Bold cells miss a limit. Neither policy fell
([r5](evaluate-r5.json), [r6](evaluate-r6.json)).

| Command | r5 | r6 |
| ---: | ---: | ---: |
| 0.00 / 0.00 / 0.00 | 0.13 / -0.05 / 0.03 | **-0.27 / -0.01 / 0.02** |
| 0.30 / 0.00 / 0.00 | 0.38 / 0.03 / 0.00 | 0.40 / 0.07 / 0.01 |
| 0.60 / 0.00 / 0.00 | **0.45 / 0.01 / 0.00** | 0.46 / 0.01 / 0.00 |
| -0.30 / 0.00 / 0.00 | -0.31 / 0.02 / -0.01 | **0.03 / 0.09 / -0.01** |
| 0.00 / 0.20 / 0.00 | 0.11 / 0.07 / -0.01 | 0.02 / 0.09 / -0.02 |
| 0.00 / -0.20 / 0.00 | 0.05 / -0.06 / 0.01 | -0.04 / -0.07 / 0.01 |
| 0.00 / 0.00 / 0.50 | **0.15 / 0.02 / 0.28** | **0.00 / 0.03 / 0.29** |
| 0.00 / 0.00 / -0.50 | **0.11 / -0.02 / -0.28** | **-0.05 / -0.04 / -0.28** |
| 0.40 / 0.00 / 0.30 | 0.39 / -0.01 / 0.12 | 0.38 / -0.01 / 0.11 |
| **Commands missed** | **3 of 9** | **4 of 9** |
| **Sum of all errors** | **1.91** | **2.15** |

In the [body-height check](body-height-r6.json) r6 did not fall in 48 starts, and its median height stayed between
0.99 and 1.02 of standing height.

**Decision: no Valkyrie policy is added.** r6 misses the limits for speed. It backs up at 0.27 m/s when told
to stand, does not walk backward, and turns at 0.28 rad/s instead of 0.5. The narrower tolerance of r6 did not help:
r5 follows the commands better than r6 and than every checkpoint of r4, and it misses the limits too.

### Can the policy know its speed?

The policy observes no speed. One observation holds the body's turning rate and tilt, the joints and the last
action, and no earlier observations. [`speed_from_observations.py`](speed_from_observations.py) measured
how well a small network can read the trunk's speed from them. 64 robots walked for 30 s each in the training
environment; 48 of them trained the network and the other 16 gave the error ([r5](speed-from-observations-r5.json),
[r6](speed-from-observations-r6.json)).

Error of the speed averaged over 1 s, forward / sideways (m/s). "The command alone" assumes the robot does exactly what it
was told, so its error is the robot's own drift:

| Estimated from | r5, told to stand | r5, all commands | r6, told to stand | r6, all commands |
| --- | ---: | ---: | ---: | ---: |
| The command alone | 0.50 / 0.11 | 0.34 / 0.12 | 0.26 / 0.15 | 0.17 / 0.09 |
| The last observation | 0.20 / 0.08 | 0.17 / 0.07 | 0.07 / 0.07 | 0.04 / 0.04 |
| The last 5 observations | 0.11 / 0.07 | 0.11 / 0.06 | 0.04 / 0.06 | 0.03 / 0.03 |
| The last 15 observations | 0.09 / 0.06 | 0.09 / 0.06 | 0.04 / 0.04 | 0.02 / 0.02 |

- **Part of the reason.** Fifteen observations halve the error that a single one leaves, in both runs.
- **Not the whole reason.** A single observation already tells r6 its speed to 0.07 m/s, and it still drifts at
  0.26 m/s. It was also still improving when it stopped: the error of its speed fell from 0.24 to 0.19 m/s in the
  second half.

## Fifth attempt (r7): earlier observations, and a critic that sees the speed

[`run_training_r7.sh`](run_training_r7.sh) repeats r6 with the same start, settings and seed. Only what the
networks see changes:

- **Both networks get the last 15 observations** (0.3 s) instead of one (`--history 15`).
- **The critic also gets the true speed** (`--critic-velocity`). It is needed only in training, so the policy
  still runs without it.

The new inputs start with zero weights, so the run begins as r5's policy. The optimizer starts afresh, which r6's did not.

Rules, fixed before the run:

1. **The policy is added** if it meets all five limits set for r4 above.
2. **The new inputs help** if r7 misses fewer than r6's 4 commands and its sum of all errors is at most 1.72, a fifth
   below r6's 2.15.
3. If they help but rule 1 fails, the same training continues once for another 1500 iterations (r8), which is judged by rule 1.
4. If they do not help, Valkyrie's training stops here, and the robot stays without a walking policy.

**Results:** Pending.
