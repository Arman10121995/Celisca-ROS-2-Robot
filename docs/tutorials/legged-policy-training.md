# Training legged policies (Training tab)

Updated October 29, 2026. This is an **experimental** training tool. Its
first policy, `go2_walk_r1`, passes one-run drive screens through the
normal launch in MuJoCo, Gazebo and Isaac
([measured](#measured-so-far)). No trained policy is qualified for
navigation, terrain or repeated missions. Read [current status](../status/CURRENT_STATUS.md)
first. A trained policy is a candidate: it needs its own measured runs
before any claim.

The GUI's **Training** page (EXPERIMENTS → Policy training) trains a
locomotion policy for a quadruped and hands the result to Launch. The same
steps run from the command line through
`ros2 run robot_lab_adapter legged-train`.

## Run

1. Open the GUI's **Training** page (EXPERIMENTS → Policy training).
2. Select a robot (`unitree_go2`, `unitree_a1`, `unitree_b2`) and task (`walk`, `turn_in_place`, `stand`, `push_recovery`).
3. Set parallel environments, iterations and seed. A run folder is created under `$ROBOT_LAB_RUNTIME_ROOT/training/` unless you name one.
4. Click **Start training**. The page plots mean return and episode length.
5. Click **Stop and export** to write a checkpoint and export `policy/` before the trainer exits. Finished runs export automatically.
6. Click **Evaluate policy** to run the exported ONNX through the deployment code and report measured body velocities in `evaluation.json`.
7. Click **Use policy in Launch** to select the robot and `loc` mode with `legged_policy:=<run>/policy`.

Or from the command line:

```bash
RUN=$ROBOT_LAB_RUNTIME_ROOT/training/go2_walk_1
ros2 run robot_lab_adapter legged-train train --robot unitree_go2 --task walk --envs 512 --iterations 1500 --out $RUN
ros2 run robot_lab_adapter legged-train evaluate --policy-dir $RUN/policy --task walk --commands "0.5,0,0;0,0,0.8;0,0,0"
```

## What it trains

| Robot | Contract of | Joints | Policy input |
|---|---|---|---|
| `unitree_go2` | `go2_himloco` | 12 | 45 |
| `unitree_a1` | `a1_legged_gym` | 12 | 45 |
| `unitree_b2` | `b2_robot_lab` | 12 | 45 |
| `unitree_go2w` | `go2w_robot_lab` | 12 legs + 4 wheels | 57 |
| `unitree_g1_29dof` | `g1_robomimic_locomotion` | 29 | 96 |
| `berkeley_humanoid_lite_sim` | upstream `policy_humanoid.yaml` (generated template) | 22 | 75 |
| `asset_anymal` (robot_assets ANYmal) | legged_gym ANYmal C (generated template) | 12 | 45 |

Each robot trains in the contract of its
[provisioned rl_sar policy](legged-policies.md). A robot without one trains
in a template written from a published open-source configuration
(`robot_lab_adapter/legged_templates.py`). ANYmal uses legged_gym's ANYmal C
values: standing pose, PD 80/2, action scale 0.5, 50 Hz. Run it in Launch
with `mode:=loc allow_experimental_assets:=true legged_policy:=<run>/policy`. The joint order, default
pose, action scale, kp/kd, torque limits, `dt` and decimation all come from
that policy. The observation is
`ang_vel, gravity_vec, commands, dof_pos, dof_vel, actions`. It has no
history and no linear velocity, because a robot does not measure its own
velocity.

- **Go2W:** the four wheel joints take velocity targets (scaled action, kd
  only), as `LeggedPolicy` runs them. Their position is zeroed in the
  observation.
- **Feet:** leaf bodies named `*foot` or `*ankle*` are the feet (the Go2W
  wheels, the G1 ankle roll links); otherwise the leaf bodies with a
  collision sphere are.
- **Go2W:** train it with `--task wheeled_walk` (robot_lab's own Go2W weights, no air-time reward).
  `go2w_walk_r2` strafes; r1, trained with `walk`, did not
  ([receipt](../status/evidence/r12-go2w-strafe-2026-11-15/README.md)).
- **Berkeley Humanoid Lite:** the trainer generates its template from the vendored
  `configs/policy_humanoid.yaml` (22 joints, unscaled observations, 250 Hz PD step, 25 Hz
  decisions). Export also writes `<policy>/bhl/`, an ONNX in BHL's commands-first order plus
  the unchanged upstream config. Run it with
  `robot_model:=berkeley_humanoid_lite_sim bhl_policy_dir:=<policy>/bhl`. Without `bhl_policy_dir`
  the launch runs a published fine-tune that turns
  ([Berkeley Humanoid Lite](legged-policies.md#berkeley-humanoid-lite-mujoco)). Where the root frame
  sits at the soles (this model), the trainer measures height at the root body's centre of mass.
- **G1:** implemented; `g1_walk_r1` did not track commands (2026-11-05). Since
  2026-12-27 its `walk` task uses Unitree's own rewards for the 29-joint G1 and a gait
  clock (four more observations), under `WALK_TASKS` in `legged_training.py`. The
  training with them is queued, so whether they work is still open.

Tasks (`robot_lab_adapter/legged_training.py`, `TASKS`):

| Task | Commands | Main reward terms |
|---|---|---|
| `walk` | vx −0.6…1.0, vy ±0.4, wz ±1.0 m/s, rad/s; 10 % zero | velocity tracking, feet air time |
| `wheeled_walk` | as `walk` | velocity tracking ×3, stand still only at zero command (wheel-legged robots) |
| `turn_in_place` | wz ±(0.3…1.0) rad/s, no translation | yaw tracking, hold position |
| `stand` | none | default pose, base height, hold position |
| `push_recovery` | none, a 0.6 m/s push every 4 s | as `stand` |
| `get_up` | none; every episode starts collapsed | uprightness, then standing height, then default pose |

Every task adds the same legged_gym-style regularisers: vertical velocity,
roll/pitch rate, tilt, torque, joint acceleration and action rate. As in
legged_gym (`only_positive_rewards`), each step's sum is clipped at zero,
so ending an episode early never pays; a fall then costs −10 once. A fall
is a tilt past 60° or the base below 40 % of its standing height above the
ground under it. `stand` and `push_recovery` earn a constant alive term.

`get_up` starts each episode from a pool of 256 collapsed states. Each is
made by dropping the robot at 80 % of its standing height with a random
roll (side, back or arbitrary), pitch and joint angles, then settling it
for 1.5 s with the joints held. A fall does not end the episode and the
step sum is not clipped. The policy earns uprightness throughout, standing
height once its tilt is under about 45°, and a penalty on joint deviation
from the default pose once it is level. The aim is the R5.2 case: getting
up from the collapsed pose a 60 N push leaves.

Options (checkboxes on the page, flags on the command line), all off by
default:

| Option | Flag | What changes |
|---|---|---|
| Randomise friction, mass, motors | `--randomize` | Each episode runs one of 16 model variants: floor and foot friction 0.5-1.25, base mass −1 to +2 kg, kp and kd ×0.9-1.1 |
| Rough terrain | `--terrain rough` (`--roughness 0.03`) | A smooth random heightfield of ±3 cm bumps (0.3-1.2 m wavelengths), flat within 1 m of the spawn |
| Observation noise | `--obs-noise 1` | legged_gym's uniform noise on angular velocity, gravity, joint positions and velocities |
| Stairs curriculum | `--terrain stairs --curriculum` (GUI: **Stairs curriculum**) | Pyramid stairs with 0.3 m treads, ten steps up and then down, starting 1 m from a flat spawn. Every 10 iterations, the rise goes up 10 % of the 2–18 cm range when the robots' mean finishing distance from the spawn exceeds 3 m, and down 5 % when it is under 1.5 m (legged_gym's terrain curriculum) |
| Hills curriculum | `--terrain slopes --slope-deg 25 --curriculum` (GUI: **Hills curriculum**) | Smooth hills 4–12 m long, flat at the centre. 80 % of the episodes start on the hills at a random place and heading, standing square to the ground. The steepest slope grows and shrinks with the same distance rule as the stairs |
| Feet that hold on a slope (flag only) | `--sticking-contacts` | First used for B2 r4. With MuJoCo's default contacts a loaded foot creeps down a 20° slope at up to 78 mm/s, so a policy can learn to rely on sliding. This uses the contact setting measured in the [foot-creep check](../status/evidence/r12-mujoco-foot-creep-2026-12-31/README.md). Use the same flag for `evaluate` |
| Quieter start (flag only) | `--init-std 0.4` | Initial action noise. The default is 1. The Barkours did not learn with the default |
| Slow commands (flags only) | `--tracking-variance 0.04 --single-axis 0.4 --slow-share 0.5` | With the default tolerance of 0.25, a robot that stands still under a 0.25 m/s command still earns 78 % of the tracking reward, so it may not move. Use a small tolerance as a second stage, with `--resume` from a policy that already walks. `--single-axis` is the share of commands on one axis: pure turns, sideways or straight. `--slow-share` is the share of commands scaled down to 15 to 50 %. Add `--entropy 0`, so that the exploration noise shrinks and does not do the stepping for the policy |
| Standing still at slow commands (flags only) | `--gait-reward 0.45 --critic-warmup 50` | For four-legged robots. Replaces `feet_air_time` with Isaac Lab's Spot rewards for stepping and trotting, which do not depend on the commanded speed. With it the [B2's fourth run](../status/evidence/r12-b2-gait-reward-2027-01-01/README.md#results) walks at 0.2 m/s, also sideways, but it lands hard and [lost the ability to climb](../status/evidence/r12-uphill-2027-01-02/README.md) after about 400 iterations. 0.45 was too much for the B2. With 0.15 and `--soft-landing 1` its [seventh run](../status/evidence/r12-b2-world-landing-2027-01-02/README.md#training) climbs and lands softly. Watch `lin_vel_error` during the run, and check climbing and landing speed on early checkpoints too. `--critic-warmup` trains only the critic for the first iterations of a `--resume` |
| Stamping (flag only) | `--soft-landing 1` | Charges the squared downward speed a foot had one policy step before it touches the ground (`feet_impact_vel` of Walk These Ways). Meant to go with `--gait-reward`. Until January 2, 2027 it measured the speed along the shin, and the [B2's sixth run](../status/evidence/r12-b2-balanced-gait-2027-01-02/README.md#results) learned to stamp around it. It now measures downwards, and in the [seventh run](../status/evidence/r12-b2-world-landing-2027-01-02/README.md#training) the fastest 1 % of landings dropped from 2.9 to 1.1 m/s. Its missions are still to come. Check the result with [landing_speed.py](../status/evidence/r12-b2-gait-reward-2027-01-01/landing_speed.py) |
| Ignored commands (flags only) | `--tracking-variance 1.0 --entropy 0.001` | Under test, not yet shown to work. For a robot that stays up but moves much faster than its command. With the default tolerance of 0.25, an error of 1.1 m/s earns 0.8 % of the tracking reward, so getting closer hardly pays. With 1.0 it earns 30 %. Go back to the default in a second stage, with `--resume` |
| Left/right symmetry (flags only) | `--mirror-samples`, `--mirror-loss 1` | For a policy that turns well one way and badly the other. `--mirror-samples` also learns from the mirror image of every sample. `--mirror-loss` adds the squared difference between the policy and its mirror image to the loss, with the given weight. The joint pairs come from the model, so all trainable robots work without a name list. A robot that is not symmetric is refused. The log then shows `mirror_error`. `--mirror-samples` only helps a policy that is nearly symmetric already: samples a lopsided policy cannot learn from are left out, and `mirror_used` shows the share that was used. It was 0 % for all five four-legged policies measured. Use `--mirror-loss` there (B2 r4 used 0.5) |
| Quieter robots (flag only) | `--quiet-share 0.25` | For a policy that stands still at commands it followed during training. The training noise can keep a robot moving that would stand still without it. This share of the robots uses 0.4 times the noise, so standing still costs reward there. Measure a policy without noise before using it. The one training with it (B2 r3) still ignored slow, backward and sideways commands |
| A policy that drifts (flags only) | `--history 15 --critic-velocity` | For a policy that cannot tell how fast it moves, because its observations hold no speed. `--history` gives both networks this many of the last observations, and the exported policy keeps them itself. `--critic-velocity` gives the true speed to the critic only, so the policy runs without it. Both work with `--resume`; a checkpoint without them gets zero weights on the new inputs. `--history` cannot be combined with `--height-scan`. Not proven yet: [Valkyrie's run r7](../status/evidence/r12-valkyrie-walk-2026-12-26/README.md#fifth-attempt-r7-earlier-observations-and-a-critic-that-sees-the-speed) is the first to use them |

Runs on hills or rough ground from before 2027-01-01 that used MuJoCo on the processor trained on ground that pushed
deeply pressed feet [sideways](../status/evidence/r12-heightfield-feet-2027-01-01/README.md). The trainer now avoids that by itself.

Before you drive a trained policy on a map, check its body height. The walking
task rewards body height only for the B2, A1, Go2, ANYmal, Valkyrie and G1; other robots can
learn to crouch while they still follow the commanded speed. `docs/status/evidence/r12-slope-training-2026-12-26/body_height.py OUT.json POLICY_DIR`
measures the height while walking and after stopping. If a robot crouches, give
it a `base_height` weight and continue the training. The weight belongs in
`walk_rewards` in `legged_templates.py` if the robot has a template there, and in
`WALK_REWARDS` in `legged_training.py` otherwise.

### Train on the GPU

The Orin's GPU can do the policy update and the physics. Install the CUDA
build of torch and MuJoCo Warp once; they go into their own directories on the
SSD and leave your own torch alone:

```bash
scripts/provision_jetson_torch.sh
scripts/provision_mujoco_warp.sh    # only for --physics warp
```

Then, in the shell that trains:

```bash
source scripts/ssd_env.sh
source scripts/gpu_torch_env.sh
ros2 run robot_lab_adapter legged-train train --device cuda --physics warp --envs 2048 ...
```

`--physics warp` moves the physics to the GPU. Use 2048 robots or more with it;
with few robots the GPU gains little. The first run compiles for about three
minutes. Leave the option out to keep the physics on the CPU. GPU physics has
been tested on the A1 and Go2 only, in short runs. `progress.jsonl` then also
has `warp_overflows` and `warp_diverged`; both should stay at 0. They count
robots with more contacts than the simulation has room for, and robots whose
simulation broke down.

Checkpoints move freely between CPU and GPU, also with `--resume`. `run.json`
records the device and the torch version. The GUI page still trains on the
CPU.

`--curriculum` with rough terrain now really scales the heightfield with
training progress. Earlier it changed only the `roughness` number and left
the terrain unchanged, so the earlier rough-curriculum runs trained on full
relief throughout.

## How it works

- **Simulator.** MuJoCo steps many copies of the robot in parallel C
  threads (`mujoco.rollout`). The model comes from the same URDF import,
  mesh staging and in-step PD actuators that the MuJoCo bridge uses
  (`robot_lab_mujoco`), on a flat floor. The policy therefore trains on the
  plant it will run on in MuJoCo.
  Robots that exist only as a MuJoCo model (Barkour, OP3) train on that
  model instead (`legged_native.py`), with its actuators replaced by the
  same PD actuators.
- **Gait clock (bipeds, optional).** A template can set `gait_hz`. The policy
  then observes a clock with the two feet half a cycle apart, and the
  `gait_contact` reward pays for each foot that is in the air or on the
  ground when the clock says so. With no command both feet should be down.
  The OP3 template uses it.
- **Learning.** PPO (`robot_lab_adapter/ppo.py`, torch on the CPU):
  - generalised advantage estimation;
  - clipped surrogate and value losses;
  - an entropy bonus and the KL-adaptive learning rate of rsl_rl;
  - running observation normalisation, frozen within each rollout.
- **Export.** `export_onnx` folds the normalisation into the first layer
  and writes a plain ONNX graph (Gemm and Elu) without the `onnx` package.
- **Policy directory.** An exported policy is an ordinary policy directory
  (`base.yaml`, `config.yaml`, `policy.onnx`, `source.json`) bound to its
  robot by `source.json`'s `profile`. `legged_policy:=<directory>` runs it
  through the same `LeggedPolicy` code as the provisioned policies.

## From the GUI

```bash
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run robot_lab_gui robot_lab_gui
```

1. Open **Policy training**. Choose the robot and task, and set the
   parallel environments, iterations and seed. A run folder is created
   under `$ROBOT_LAB_RUNTIME_ROOT/training/` unless you name one.
2. **Start training.** The page plots mean return and episode length and
   shows the reward terms, KL, learning rate and steps per second. The
   trainer runs as its own process. It keeps running if the window closes,
   and the page finds it again on reopening.
3. **Stop and export** writes a `STOP` file and signals the trainer. It
   saves a checkpoint and exports `policy/` before it exits. Finished
   runs export automatically.
4. **Evaluate policy** runs the exported ONNX through the deployment code
   in the training simulator. It reports the measured body velocities for
   a few commands in `evaluation.json`.
5. **Use policy in Launch** selects the robot and `loc` mode and turns the
   legged policy on. The command then carries `legged_policy:=<run>/policy`.
   The Launch column shows the trained policy, with **Clear** to go back
   to the rl_sar policy. Another robot never receives it.

When you continue a run, or train on harder ground, add `--entropy 0.001`
(the default is 0.01). Then check `action_std` in `progress.jsonl`. If it keeps
growing while `mean_return` falls, stop and go back to an earlier checkpoint.
If `terrain_level` stays at 0 for several hundred iterations, the robot is
probably standing still. A small `--tracking-variance` can cause that in a run
from scratch, so use it only to continue a policy that already walks.

Resume a run from any `checkpoints/model_NNNNN.pt` or `latest.pt` with
**Resume from**.

## From the command line

```bash
RUN=$ROBOT_LAB_RUNTIME_ROOT/training/go2_walk_1
ros2 run robot_lab_adapter legged-train train --robot unitree_go2 --task walk --envs 512 --iterations 1500 --out $RUN
ros2 run robot_lab_adapter legged-train evaluate --policy-dir $RUN/policy --task walk --commands "0.5,0,0;0,0,0.8;0,0,0"
ros2 launch robot_lab_bringup simulated_robot.launch.py mode:=loc simulator:=mujoco \
    map_name:=nav_empty robot_model:=unitree_go2 legged_policy:=$RUN/policy gui:=false
```

`train` writes into the run folder:

- `run.json`, the settings, revision and trainer PID;
- `progress.jsonl`, one line per iteration;
- `checkpoints/`;
- `trainer.log`, when started from the GUI;
- `policy/` at the end.

`ros2 run robot_lab_adapter legged-train export --checkpoint … --out …` exports any checkpoint.

### Terrain heights (`--height-scan`)

`--height-scan` adds legged_gym's height measurements to the observation:
a 17 × 11 grid of points 0.1 m apart around the base, in its yaw frame.
Each value is clip(base height above the terrain there − 0.5, −1, 1) × 5.

- The exported `config.yaml` lists the `height_scan` term and its grid.
- On MuJoCo, the launch then has the simulator ray-cast the same grid and
  publish it on `/legged/height_scan`.
- Other simulators refuse such a policy for now.

`--resume` with a blind checkpoint widens it with zero weights on the new
inputs, so training starts from the blind policy's behaviour.

`--riser-start` (default 0.3) is the share of stairs episodes that start
just before a riser.

## Measured so far

- **Pipeline smoke run** (Go2, `stand`, 64 environments, 4 iterations):
  it trains, writes checkpoints, exports a policy directory that loads as
  an ordinary policy, and evaluates through `LeggedPolicy` without falling.
- **First trained policy, `go2_walk_r1`** (Go2 `walk`, 512 environments,
  2000 iterations, 24.6 M steps in 73 minutes, flat floor, no options;
  [evidence](../status/evidence/training-2026-10-19/README.md)):
  - In the training environment it tracks every evaluated command within
    0.03 m/s and 0.03 rad/s.
  - Through the normal launch (`legged_policy:=<run>/policy`) on
    `nav_empty` it walks, arcs, reverses, strafes and stops in MuJoCo,
    Gazebo and Isaac.

  | | MuJoCo | Gazebo | Isaac |
  |---|---|---|---|
  | straight, 0.4 m/s | 0.378 | 0.332 | 0.221 |
  | spin in place, 1.0 rad/s | 0.981 | 0.833 | 0.641 |
  | strafe, 0.3 m/s | 0.285 | 0.224 | 0.131 |

  The provisioned `go2_himloco` policy turns on the spot at 0.01 / 0.02 /
  0.43 rad/s in the same check. Isaac is the weakest transfer. These are
  one-run drive screens, not navigation or terrain qualification.
- **Speed** on the 12-core Orin: 512 environments × 24 steps take 1.8-2.3 s
  per iteration (about 0.7 s of physics at 17-23 k steps/s, the rest the
  PPO update). That is about 20 M environment steps an hour. On the GPU the
  update takes 0.37 s instead of 1.40 s (512 × 24 samples, 45 observations).
  With GPU physics as well, an A1 hill iteration takes 1.13-1.18 s with 512
  robots and 2.0-2.35 s with 2048, against 2.45 s with 512 on the CPU. That is
  about four times the samples per hour. Only short GPU runs have been timed.

## Limits

- On the CPU a useful walk needs hours; `stand` needs minutes.
- torch from PyPI does not see the Orin's GPU, because it needs a newer driver
  than JetPack 6 has. Use `scripts/provision_jetson_torch.sh`.
- Randomisation, terrain, noise and delay are optional. A policy may fit the
  MuJoCo plant and fail in Gazebo or Isaac.
- The launch checks that a policy belongs to its robot, but not that it
  works. Measure a trained policy (`sim_drive_check.py`, the mission
  screens) before relying on it. The Stop, command-loss and neutral paths
  of `legged-policy-controller` apply to it as to any policy.
