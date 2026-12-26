# A walking policy for Valkyrie (R3.6/R12, 2026-12-26)

NASA's Valkyrie (R5) is imported and its joints answer to lab servos while it hangs by the
pelvis ([joint control](../r36-valkyrie-2026-12-26/README.md)). It cannot walk. No walking
policy or walking configuration for it was found in the open, so the lab trainer gets a
template for it. **The training is queued. There is no policy yet.**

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

## Run

[`run_training.sh`](run_training.sh) trains 2000 iterations of 512 robots on flat ground
(24.6 million steps), then measures nine commands of 10 s each into `evaluate-r1.json`.
A `policy_lab_valkyrie` robot is added only if the policy walks.
