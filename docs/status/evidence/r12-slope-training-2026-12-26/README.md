# Hill policies for the four-legged robots (R12)

Most failing cells in the support matrix are legged robots on hills. The
planner reaches the goals, but the walking policies follow slow, sideways and
turning commands badly, so the robot stops short or cannot face the goal. This
folder measures that and trains replacements.

**State on December 27, 2026:** nothing is adopted yet. The second A1 run (r2)
turns much better than the deployed policy and walks backward somewhat better.
Forward it is 6 to 20 % too fast, where the deployed policy is 3 to 16 % too
slow, and sideways it is 64 % too fast. In the simulators it crouches and
passed 3 of 11 missions, the deployed policy 6 of the same 11, so it is not
adopted. The second B2 run (r2)
follows forward and turning commands much better than the deployed policy in the
trainer, but in the simulators it crouches and passed none of its six hill
missions. The deployed policy passed four of the same six. The third B2 run (r3)
no longer crouches. It is closer to the commands that navigation sends than the
deployed policy, but walks a third too fast and ignores slow turns, backward and
sideways commands. It passed one of six hill missions. The first B2 run is worse than
the deployed policy, and the first A1 run learned to stand still. Go2 and G1
GPU runs completed. See the December 30 comparison below. The third A1 run (r3)
passed 2 of 11 missions on December 31, the deployed policy 5 of the same 11, so
it is [not adopted](#a1-r3-on-the-hill-missions-december-31) either.

## Measurement

`slope_tracking.py` runs each policy through the deployment code on the
trainer's hills: 24 starts per command, 6 s each, no noise. The table gives the
median share of the commanded speed that the robot achieved, on level ground /
on hills up to 25°. 1.00 is perfect.

| Command | B2 deployed | B2 r1 | B2 r1 at 450 | B2 r2 | B2 r3 | A1 deployed | A1 r1 | A1 r2 |
|---|---|---|---|---|---|---|---|---|
| Forward 0.4 m/s | 0.37 / 0.40 | 1.48 / 1.09 | 0.00 / 0.01 | 0.81 / 0.87 | 1.34 / 1.31 | 0.91 / 0.90 | 0.10 / 0.07 | 1.15 / 1.11 |
| Forward 0.2 m/s | 0.00 / 0.00 | 2.17 / 0.96 | 0.00 / 0.01 | 0.01 / 0.02 | 0.00 / 0.01 | 0.88 / 0.84 | 0.00 / 0.01 | 1.16 / 1.20 |
| Forward 0.4 m/s with left turn 0.4 rad/s | 0.79 / 0.75 | 1.23 / 0.99 | 0.49 / 0.54 | 0.78 / 0.82 | 1.09 / 1.07 | 0.97 / 0.94 | 0.37 / 0.35 | 1.06 / 1.07 |
| Backward 0.3 m/s | 0.70 / 0.72 | 0.00 / 0.00 | 0.68 / 0.63 | 0.00 / 0.00 | -0.01 / 0.01 | 0.56 / 0.59 | 0.00 / 0.00 | 0.75 / 0.68 |
| Sideways 0.2 m/s | 0.01 / 0.01 | 0.07 / 0.03 | 0.00 / 0.01 | 0.00 / 0.00 | 0.02 / 0.03 | 0.22 / 0.24 | 0.00 / 0.00 | 1.64 / 1.64 |
| Turn left 0.5 rad/s | 0.66 / 0.67 | 0.74 / 0.74 | 0.66 / 0.64 | 0.71 / 0.75 | -0.01 / 0.01 | 0.02 / 0.02 | 0.41 / 0.42 | 1.18 / 1.15 |
| Turn left 0.8 rad/s | 0.84 / 0.81 | 0.83 / 0.85 | 0.83 / 0.82 | 0.88 / 0.88 | 0.98 / 0.97 | 0.73 / 0.68 | 0.48 / 0.47 | 1.14 / 1.13 |
| Turn right 0.5 rad/s | 0.59 / 0.58 | 0.04 / 0.05 | 0.01 / 0.01 | 0.85 / 0.83 | 0.70 / 0.68 | 0.35 / 0.36 | 0.94 / 0.88 | 0.99 / 0.98 |
| Falls, all 9 commands (of 216) | 0 / 0 | 1 / 6 | 0 / 0 | 0 / 3 | 1 / 5 | 0 / 0 | 4 / 12 | 0 / 0 |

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

It still stands still for backward, sideways and 0.2 m/s commands. The training
noise hides this from the trainer. `noise_tracking.py` ran r2 with its own noise
at three strengths ([b2-r2-noise.json](b2-r2-noise.json)). Median share of the
command on level ground:

| Command | No noise | 0.4 × noise | Full noise |
|---|---|---|---|
| Forward 0.4 m/s | 0.81 | 0.89 | 0.92 |
| Forward 0.2 m/s | 0.01 | 0.03 | 0.77 |
| Backward 0.3 m/s | 0.00 | 0.00 | 0.29 |
| Sideways 0.2 m/s | -0.01 | 0.00 | 0.24 |

On 25° hills the pattern is the same. At 0.4 times the noise the robot stands
still too, so the trainer can see the fault on such robots.
`run_training_b2_r3.sh` then continues from r2 with a quarter of the robots on
0.4 times the noise (`--quiet-share 0.25`), with left/right mirrored samples and
with a reward for body height (see below).

### B2 r2 on the hill missions

`run_hill_missions.sh` drove r2 and the deployed policy to the same goals. A
mission passes if both goals are reached within 0.30 m of the true position and
the robot stops within 3.0 s.

| Test | Deployed | r2 |
|---|---|---|
| Hill missions, MuJoCo | 2 of 3 | 0 of 3 |
| Hill missions, Isaac | 2 of 3 | 0 of 3 |
| Aborted goals in those six missions (of 12) | 2 | 10 |
| Longest time to stop | 0.76 s | 7.64 s |
| Lowest body height above the ground | 0.44 to 0.52 m | 0.18 to 0.24 m |
| Flat obstacle map, MuJoCo, one mission | failed, 0.32 m from goal B | failed, both goals aborted |
| Flat obstacle map, Isaac, one mission | failed, 0.57 m from goal B | failed, both goals aborted |
| Stop test, MuJoCo | failed | failed |
| Stop test, Isaac | passed | failed |

Neither policy fell. r2 is not adopted.

The B2 should stand 0.52 m high. r2 walks at about 0.37 m, sinks to about 0.2 m
when it stops, and then barely moves again. The walking task gave no reward for
body height, and a training episode only ended below 40 % of the standing
height, so crouching cost nothing. `slope_tracking.py` reports speed and falls
only and did not show it.

Since December 27 the B2's walking reward has a body-height weight of -40. At
0.15 m too low this costs 0.9 points, against at most 4.5 for following the
command.

### B2 r3

r3 continues from r2 for 1,500 iterations with that reward, with a quarter of the
robots on less noise and with mirrored samples.

- **The crouch is gone.** r3 walks at 0.89 to 0.94 of the standing height and
  stands at 0.95 to 0.98 of it.
- **Commands navigation sends.** At 0.4 m/s forward it is 34 % too fast, where
  the deployed policy is 63 % too slow. A left turn at 0.8 rad/s is 2 % off
  (deployed 16 %), and forward with a turn 9 % off (deployed 21 %).
- **Commands it ignores.** It stands still when told to turn left at 0.5 rad/s, to
  walk backward, sideways or at 0.2 m/s. r2 still made that left turn. The
  quieter robots did not cure this.
- **Falls.** 1 of 216 starts on level ground and 5 of 216 on 25° hills. The
  deployed policy never fell.
- **Sideways drift.** Told to walk forward at 0.4 m/s, it also drifts sideways at
  0.09 m/s.

r3 beats the deployed policy at the commands navigation sends, which is the rule
for driving the hill missions. The [paired trials](hill-missions-b2-r3/) used the same goals as before
(`run_hill_missions.sh b2`). r3 is one run with one seed.

### Why the mirrored samples did not help

r3 became more lopsided, although it also learned from the left/right mirror
image of every sample. Its mirror error rose from 4.2 to 6.4 during the training.

PPO weighs a sample by how likely the present policy is to take its action. A
lopsided policy almost never takes the mirrored action, so the weight is about
zero and the sample teaches nothing. `mirror_reach.py` counts the samples that
still have a usable weight (above e⁻³), for 8 robots over 100 steps on flat
ground:

| Checkpoint | Mirror error | Usable mirrored samples |
|---|---|---|
| B2 r2 | 6.00 | 0 % |
| B2 r3 | 7.09 | 0 % |
| A1 r2 | 2.86 | 0 % |
| Go2 `go2_rough_r1` | 1.99 | 0 % |
| ANYmal `anymal_walk_r2` | 5.24 | 0 % |
| Valkyrie r1, iteration 550 | 0.45 | 23 % |

In r3 half of every batch was therefore empty and halved the useful gradient. Since
December 27 the trainer leaves such samples out and logs the share it used as
`mirror_used`. A policy that is already lopsided needs `--mirror-loss`, which
still has a gradient there. No robot has been trained with that option yet.

### Other trained policies crouch too

`body_height.py` measures the body height while walking and after stopping, as a
share of the standing height the trainer uses. Each value below is the range of
the medians over four commands (forward, turn, both, stand) on level ground, with
12 starts each.

| Robot (standing height) | Policy | Walking | After a stop |
|---|---|---|---|
| B2 (0.523 m) | deployed | 1.00 to 1.01 | 0.99 to 1.00 |
| B2 | r2 | 0.68 to 0.75 | 0.51 to 0.74 |
| B2 | r3 | 0.89 to 0.98 | 0.89 to 1.00 |
| A1 (0.302 m) | deployed | 0.87 to 0.96 | 0.91 to 0.94 |
| A1 | r2 | 0.65 to 0.69 | 0.67 to 0.69 |
| Go2 (0.320 m) | deployed `go2_moe_cts` | 1.11 to 1.21 | 1.11 to 1.14 |
| Go2 | `go2_himloco` | 0.78 to 0.82 | 0.78 to 0.80 |
| Go2 | `go2_rough_r1` | 0.61 to 0.69 | 0.67 to 0.70 |
| G1 (0.778 m) | deployed | 0.97 to 0.99 | 0.99 |
| G1 | `g1_walk_r1` | 0.93 | 0.92 to 0.93 |
| ANYmal (0.497 m) | `anymal_walk_r2` | 0.65 to 0.67 | 0.63 to 0.64 |

Every four-legged policy trained here without a body-height reward walks at about
two thirds of the standing height. A1 r3 and Go2 r1 start from `go2_rough_r1`, and ANYmal r3 from
`anymal_walk_r2`, so they would have kept the crouch. These three robots now
have a body-height weight as well: -40 for the A1 and Go2, -10 for the ANYmal. At
the crouch measured here it costs a fifth of the reward for following the
command, as for the B2. The trainings had not started when this was added. The G1
has -10 through the rewards described under [G1 r1](#g1-r1).

The A1 does worse in the simulators with the crouch too
([missions](#a1-r2-on-the-hill-missions)). That does not prove that the crouch
is the cause.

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

### A1 r2

`run_training_low_entropy.sh a1` started from that Go2 network with a tenth of
the entropy bonus and ran 1,500 iterations. The hills reached their full 25°
within 300 iterations, and the noise shrank from 0.29 to 0.25. The main
gain is turning: 0.98 to 1.18 of the command both ways, where the deployed
policy hardly turns left at 0.5 rad/s. Forward is no better, only too fast
instead of too slow. Backward is still short, at 0.68 to 0.75 of the command.
Told to stand, it drifts less than 3 mm/s. It is one run with one seed,
measured on the trainer's own hills.

### A1 r2 on the hill missions

Both policies drove the same 11 missions, at the same goals. A mission passes
if both goals are reached within 0.30 m of the true position and the robot
stops within 3.0 s.

| Test | Deployed | r2 |
|---|---|---|
| `generated_hills_legged` (15°), MuJoCo | 1 of 3 | 1 of 3 |
| `generated_hills_legged` (15°), Isaac | 2 of 3 | 1 of 3 |
| `generated_hills` (25°), MuJoCo | 1 of 3 | 1 of 3 |
| Flat obstacle map, MuJoCo, one mission | passed | failed, 0.47 m from goal A |
| Flat obstacle map, Isaac, one mission | passed | failed, 0.34 m from goal A |
| Aborted or timed-out goals on the hills (of 18) | 4 | 5 |
| Longest time to stop | 0.88 s | 1.38 s |
| Median body height above the ground, per mission | 0.26 to 0.27 m | 0.20 to 0.21 m, except two runs with long stops (0.24 and 0.27 m) |
| Lowest body height | 0.18 m | 0.12 m |
| Stop test, MuJoCo and Isaac | passed | passed |

r2 is not adopted. On the hills alone the difference is one mission in nine, too
little to separate the two policies. On the flat map r2 fails both missions that
the deployed policy passes. The better turning in the trainer did not help here.

In seed 1 on MuJoCo both policies missed goal B by 0.49 m. Localization was off
by 0.09 m with the deployed policy and by 0.05 to 0.30 m with r2, so it is not
the main reason. r2 stood about 0.6 m from that goal for some 250 s.

The support matrix lists the deployed policy only, and accepts 0.25 m instead of
0.30 m. There the same nine hill missions count as 0 of 3, 1 of 3 and 1 of 3.

### G1 r1

`g1_walk_r1` trained with the four-legged robots' rewards. After 1,500
iterations it still missed the commanded speed by 0.8 to 1.0 m/s, and its noise
had doubled. The queued G1 hill training would have used the same rewards, so it
was withdrawn before it started and replaced by `run_training_g1.sh`.

The new rewards are Unitree's own for the 29-joint G1
([unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab), commit
4960b847, Apache-2.0). They add a gait clock with a 0.8 s step cycle, a small
reward for staying up, a weight on body height, and penalties for moving the arms
and for turning the waist and hips sideways. Four things differ from the original.
The action-rate penalty is five times weaker, as in Unitree's older
unitree_rl_gym. A torque penalty replaces the energy term. Turns reach 1 rad/s
instead of 0.2. The joint-limit, foot-clearance and body-contact terms are left
out. The run also uses mirrored samples and the mirror loss, like the queued
Valkyrie run.

These criteria were fixed before the run. The policy goes on to the hill missions
only if all of them hold on level ground and on 15° hills:

- it falls no more often than the deployed policy (216 starts per slope);
- the median distance of the achieved share from 1, over the eight moving
  commands, is smaller than the deployed policy's;
- told to stand, it drifts at most 0.05 m/s (median);
- the median body height, walking and after a stop, is at least 0.9 of the
  standing height.

## Training on the GPU

`run_training_gpu.sh` runs the remaining trainings with physics and policy
update on the Orin's GPU and 2,048 robots instead of 512. In short A1 runs this
collected 26,000 to 32,000 robot steps per second, against 14,700 for A1 r2 on
the CPU, and the update is faster too. Per hour that is about four times the
samples.

| | Robots | Seconds per iteration |
|---|---|---|
| A1 r2, CPU | 512 | 2.45 |
| GPU | 512 | 1.13 to 1.18 |
| GPU | 2,048 | 2.0 to 2.35 |

The GPU runs shared the machine with a CPU training. They were too short to
judge the walking. `run_training_gpu.sh a1` therefore repeats A1 r2 as r3. The
repeat has four times the samples per iteration and, since December 27, a reward
for body height, so it checks that GPU physics gives a usable policy, not that
both paths learn the same.

The timing runs also showed a fault that the CPU path had too: the curriculum
set its first, flat level only after the robots had been placed. About 2 % of
them started inside a full-size hill. The level is now set first. A1 r2 trained
with the fault; it affects only the first episode.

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
- `mirror_reach.py`: how lopsided a checkpoint is, and how many mirrored samples it
  can learn from.
- `noise_tracking.py`: the same measurement with the training noise on and off.
- `body_height.py`: body height while walking and after stopping, with
  `body-height-<robot>.json`.
- `run_training_low_entropy.sh`: A1 r2. Its Go2 and G1 parts were stopped
  before they began and moved to the next script.
- `run_training_gpu.sh`: Go2 r1 and A1 r3 from `go2_rough_r1` on the GPU. Its G1
  part was withdrawn before it started.
- `run_training_g1.sh`: G1 r1 from scratch on the GPU, with Unitree's rewards.
- `hill-missions-b2-r2/`: the reports of the B2 r2 round, deployed and trained
  policy, and `matrix-batch.yaml` for the deployed one.
- `hill-missions-a1-r2/`: the same for the A1 r2 round.
- `hill-missions-a1-r3/`: the same for the A1 r3 round.
- `run_hill_missions.sh`: saved-map hill missions, only for a policy that beats
  the deployed one in the table above at the commands navigation sends.
- `<robot>-deployed.json`, `<robot>-r1.json`: the measurements, with logs.
- `a1-go2-network.json`: the Go2 network on the A1.

## December 30 comparison

Each slope has 216 starts across nine commands. The last column shows the
median fraction of the requested 0.4 m/s forward speed on level ground.

| Candidate | Falls at 0° | 15° | 25° | Speed fraction |
|---|---:|---:|---:|---:|
| A1 r3 | 0 | 0 | 2 | 1.412 |
| Go2 r1 | 0 | 0 | 1 | 1.191 |
| G1 r1 | 0 | 190 | 183 | 3.001 |

Keep the deployed policies pending mission results. A1 r3's minimum median
height was 87.3% on level ground and 87.5% at 15°.

B2 r3 passed only MuJoCo seed 1 on hills (1/6 versus 4/6 deployed).
It failed both flat missions (deployed 1/2) and both Stop checks
(deployed 2/2). See [deployed](hill-missions-b2-r3/deployed/) and
[trained](hill-missions-b2-r3/trained/) reports. Retain the deployed policy.

Go2 r1 passed the [height screen](body-height-go2-r1.json) with minimum
walking or stopped medians of 86.7% at 0° and 87.1% at 15°. This clears
the 85% threshold to attempt the hill comparisons.

Across noise scales 0, 0.4 and 1, [A1 r3](a1-r3-noise.json) fell 3, 1
and 4 times at 25°. [Go2 r1](go2-r1-noise.json) fell 1, 0 and 0 times.
Each group had 216 starts. Both had zero falls in the level groups.
These are separate trials from the table above. In the [mirror probe](mirror-gpu-runs.log),
the fractions of samples within the likelihood cutoff were 0 for A1 r3
and Go2 r1 and 0.136 for deployed B2 at the assumed standard deviation 0.3.

## December 31 Go2 decision

Keep the deployed policy. Each simulator used eight paired hill seeds,
one flat route and one Stop screen with twelve movement phases.
The [revision and policy hash](hill-missions-go2-r1/revision.txt) and
[run order](hill-missions-go2-r1/progress.txt) identify the comparison.

| Simulator | Policy and reports | Hills | Flat | Stop | Peak late speed |
|---|---|---:|---|---|---:|
| MuJoCo | [Deployed](hill-missions-go2-r1/deployed/) | 6/8 | Pass | Fail | 0.021 m/s |
| MuJoCo | [r1](hill-missions-go2-r1/trained/) | 2/8 | Pass | Pass | 0.008 m/s |
| Gazebo | [Deployed](hill-missions-go2-r1/deployed/) | 7/8 | Fail | Fail | 0.027 m/s |
| Gazebo | [r1](hill-missions-go2-r1/trained/) | 0/8 | Fail | Pass | 0.001 m/s |

The deployed policy exceeded the 0.020 m/s Stop threshold in one phase per
simulator. r1 improved stopping but completed only two of sixteen hill routes.

## A1 r3 on the hill missions (December 31)

r3 is not adopted. Both policies drove the same nine hill missions at the same
goals, and one flat mission per simulator. A mission passes if both goals are reached within
0.30 m of the true position and the robot stops within 3.0 s.

| Test | Deployed | r3 |
|---|---|---|
| `generated_hills_legged` (15°), MuJoCo | 1 of 3 | 0 of 3 |
| `generated_hills_legged` (15°), Isaac | 2 of 3 | 0 of 3 |
| `generated_hills` (25°), MuJoCo | 0 of 3 | 0 of 3 |
| Flat obstacle map, MuJoCo, one mission | passed | passed, 0.300 m from goal A |
| Flat obstacle map, Isaac, one mission | passed | passed |
| Aborted or timed-out goals on the hills (of 18) | 4 | 7 |
| Longest time to stop | 0.90 s | 0.64 s |
| Stop test, MuJoCo and Isaac | passed | passed |

r3 no longer crouches and turns well, but it walks 41 % faster than a 0.4 m/s
command. In two missions it walked and turned near goal B until the 600 s limit.
The deployed policy never ran out of time.

The deployed policy passed fewer hill missions than on December 27 at the same
goals (3 of 9 now, 4 of 9 then), so one mission more or less means nothing here.
Five of its goals were reported as reached and were still more than 0.25 m off, all
at goal B. On Isaac the robot once stalled 0.5 m short of goal B while climbing 16 to
18°, and slid from 0.59 m to 1.13 m within about 1.5 s of the last command. On
MuJoCo, feet that [slide slowly downhill](../r12-mujoco-foot-creep-2026-12-31/README.md)
contribute to that. A comparison with better foot contacts is queued. No further
A1 or B2 training starts before it is judged, because the policies train with the same
sliding contacts.

The [reports](hill-missions-a1-r3/), [run order](hill-missions-a1-r3/progress.txt)
and [revision and policy hash](hill-missions-a1-r3/revision.txt) are included. The
support matrix lists the deployed policy only and accepts 0.25 m. There its nine hill
missions count as 0 of 3, 1 of 3 and 0 of 3.

## Routes over gentler ground (December 31)

The navigation map knows only free ground and slopes above its limit. The G1
slips on Isaac on a 17–22° rise of the 25° map (seed 2, 3/3 missions aborted), so
costs that grow with the slope were tried offline. [graded_routes.py](graded_routes.py)
plans the 26 recorded hill missions with Nav2-like step costs. It treats the robot
as a point with its inflation and ignores turning radius.

| Map | Costs | Total route | On ground above 15° | Mean of each route's steepest point |
|---|---|---:|---:|---:|
| 25°, 17 missions | free or blocked | 246.8 m | 24.7 m | 18.1° |
| 25°, 17 missions | rising from 8° to 25° | 244.9 m | 21.8 m | 18.1° |
| 25°, 17 missions | rising from 5° to 20° | 243.5 m | 25.6 m | 18.7° |
| 15°, 9 missions | free or blocked | 157.0 m | 0 | 11.7° |
| 15°, 9 missions | rising from 8° to 25° | 156.6 m | 0 | 11.6° |

The goals lie behind steep rises, so there is little to choose. The G1's failing
mission still climbs 21° to its first goal. Graded costs are not built. The G1
stays on the 15° map, as the tutorial says.
