# A walking policy for Valkyrie (R3.6/R12, 2026-12-26)

NASA's Valkyrie (R5) is imported and its joints answer to lab servos while it hangs by the
pelvis ([joint control](../r36-valkyrie-2026-12-26/README.md)). It cannot walk. No walking
policy or walking configuration for it was found in the open, so the lab trainer gets a
template for it. **The first training learned to balance but not to follow commands. A
second one is queued. There is no usable policy yet.**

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

## Second run (r2, then r3): queued

[`run_training_r2.sh`](run_training_r2.sh) continues from iteration 550, which already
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
