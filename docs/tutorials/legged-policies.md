# Model-matched legged policies (rl_sar): implementation and limits

Documentation updated December 23, 2026 against master. Read
[current status](../status/CURRENT_STATUS.md) first. This tutorial
describes an **experimental** operator path. Flat-ground walks on
`/cmd_vel` are measured for each robot and backend listed below
([evidence](../status/evidence/p7-rl-sar-mujoco-walk-2026-10-12/README.md)).
Navigation and slam mapping are measured on one obstacle world per robot
and backend (2026-10-13). The Go2 climbs and descends stairs on MuJoCo, Isaac and
Gazebo ([Stairs](#stairs-go2-experimental-2026-12-23)); other terrain and push
recovery are not qualified.

The lab runs selected locomotion policies from
[rl_sar](https://github.com/fan-ziqi/rl_sar)
revision `376d42c9` (Apache-2.0, license and per-policy provenance kept under
`src/robot_lab_adapter/policies/rl_sar/`) on the lab's own robot models.
`robot_lab_adapter/legged_policy.py` reproduces rl_sar's exact observation,
history, scaling, action and PD contract (`ComputeObservation`,
`ObservationBuffer`, `ComputeOutput` at the pinned revision). Each
backend applies the policy's trained PD law at the physics rate, not over
ROS:

- **MuJoCo:** general actuators (`robot_lab_mujoco/joint_pd.py`).
- **Isaac:** PhysX joint drives carrying the gains, at the policy's 200 Hz.
- **Gazebo:** an effort `joint_trajectory_controller` in the description's
  ros2_control (Go2).

## Provisioned policies

| Policy | Robot model | Joints | Input | Notes |
|---|---|---|---|---|
| `go2_himloco` | `unitree_go2` | 12 | 270 (6-frame history) | Flat-ground velocity policy; the default until December 23. Select it by name |
| `go2_moe_cts` | `unitree_go2` | 12 | 450 (10-frame history) | Climbs stairs; from [go2_rl_lab](https://github.com/wty-yy/go2_rl_lab) (MIT), not rl_sar. **The Go2's default** |
| `go2w_robot_lab` | `unitree_go2w` | 16 (4 wheel) | 57 | Legs position, wheels velocity |
| `a1_legged_gym` | `unitree_a1` | 12 | 270 | Flat-ground velocity policy |
| `b2_robot_lab` | `unitree_b2` | 12 | 45 | Flat-ground velocity policy |
| `g1_robomimic_locomotion` | `unitree_g1_29dof` | 29 | 96 + LSTM state | Humanoid; recurrent actor exported with its LSTM state as explicit inputs |

## Measured walks (2026-10-12)

The MuJoCo column was measured before MuJoCo loaded robots at their source mass.
Since December 23 the A1 walks about 2 % slower there and the Go2 turns on the
spot less ([round](../status/evidence/p9-mujoco-source-mass-2026-12-23/README.md)).
Isaac loads the source mass since the same day: the A1, Go2 and B2 move within about
4 % of before, and ANYmal (`anymal_walk_r2`), which had not moved there, walks
at 0.31 m/s ([round](../status/evidence/p9-isaac-source-mass-2026-12-23/README.md)).

Each cell is the forward speed for a 0.4 m/s command, then the yaw rate
for a 1.0 rad/s turn on the spot. Simulator truth, flat map.

| Robot / policy | MuJoCo | Isaac | Gazebo |
|---|---|---|---|
| Go2 / go2_himloco | 0.355; no spin (0.014) | 0.385; 0.43 | 0.374; no spin (0.020) |
| Go2 / go2_moe_cts (2026-12-23) | 0.351; 0.99 | 0.359; 0.99 | 0.370; 0.99 |
| A1 / a1_legged_gym | 0.359; 0.93 | 0.386; 0.91 | not available |
| B2 / b2_robot_lab | 0.258; 0.89 | **0.651, still drifting 0.16 m/s after stop** | not available |
| Go2W / go2w_robot_lab | 0.292; 0.90 | 0.280; 0.88 | not available |
| G1 / g1_robomimic_locomotion | 0.386; 0.98 | 0.376; 0.93 | not available |

Each directory keeps the upstream `base.yaml`/`config.yaml` unchanged and a
`source.json` recording the upstream revision, TorchScript hash, ONNX hash
and the exact robot profile the checkpoint was trained for. A policy is
only ever paired with that model: `legged_policy:=` for a different
`robot_model` fails at launch with the binding printed, and there is no
"closest robot" fallback. Re-export or add policies with
`scripts/provision_rl_sar_policies.py`, or
`scripts/provision_go2_rl_lab_policy.py` for `go2_moe_cts`.

## Run

Localization mode, simulation only. MuJoCo (opt-in):

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=42   # unused domain; see the Go2 tutorial
ros2 launch robot_lab_bringup simulated_robot.launch.py \
    mode:=loc simulator:=mujoco map_name:=nav_empty \
    robot_model:=unitree_go2 legged_policy:=go2_moe_cts gui:=false
```

In Isaac (all five robots) and Gazebo (Go2), the robot's policy is
selected automatically, because nothing else keeps it upright there.
`legged_policy:=none` turns it off:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
    mode:=loc simulator:=isaac map_name:=nav_empty robot_model:=unitree_g1_29dof gui:=false
```

In the GUI:

1. Select the robot and the `loc` mode.
2. In MuJoCo, enable "Model-matched legged policy (rl_sar, experimental)"
   in the Launch column. In Isaac/Gazebo the policy is always on and the
   checkbox is disabled.

The command preview shows the exact `legged_policy:=` value.

What the launch does:

- builds the policy's `joint_pd_config` from its own contract and hands it
  to the MuJoCo bridge, which adds one PD actuator per joint
  (`<joint>_pd`, implicitfast integration) and spawns the robot at the
  policy's default pose;
- replaces the passive joint hold and, on Go2, the stance-gait effort
  controller — never both;
- starts `legged-policy-controller`, which runs the policy at its trained
  period (`dt x decimation`, 50 Hz for the provisioned policies) from
  `/joint_states` and `/imu/out`, and publishes targets on
  `/legged_policy/joint_targets`.

Commands arrive on the same topics as the other controllers
(`/robot_lab_controller/cmd_vel_unstamped`, `/cmd_vel`), so the normal GUI
Drive pad works; `(vx, vy, wz)` is clamped to the controller's limits
(default `0.8 0.4 1.0`).

## Mapping and navigation (experimental, 2026-10-13)

In `slam` and `nav` modes, MuJoCo, Isaac and Gazebo select the robot's
policy automatically, as Isaac and Gazebo already do in `loc`. The GUI
fills in the policy for these modes.

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
    mode:=nav simulator:=mujoco map_name:=nav_obstacle robot_model:=unitree_go2 gui:=false
```

**Odometry.** A walking robot has no wheels to count, so
`leg_odometry` estimates the trunk velocity from the stance feet:

- forward kinematics of each foot from `/joint_states` (URDF), plus the IMU
  rate, gives `v = -(J q̇ + ω × p)` for each foot on the ground;
- a foot counts as stance when it is within 3 cm of the lowest foot and
  agrees with the previous estimate (swing feet near the ground would
  otherwise make the robot look 20-40% slower). With three or more feet,
  heights are measured from the plane through the feet, so on a slope the
  uphill feet still count (2026-12-18; the G1 keeps the gravity rule);
- a ball foot rolls over its contact as the leg sweeps, and that motion is
  added (2026-12-25; without it the distance read 5-11% short);
- the result is published on `/leg_odometry`, and the EKF uses it as
  `odom0`. AMCL then corrects the drift against the map.

On a 9 m walk the leg odometry ends 1.3-7.1% of the distance from truth.

**Navigation.** Regulated Pure Pursuit drives the policy through
`/cmd_vel`. The per-robot overlays in
`src/robot_lab_navigation/config/robots/` set the footprints, a minimum
speed each gait actually walks at, and no turn ramp (a gait that ignores
0.1 rad/s would never start turning). The Go2's goals check position only,
not heading.

**Go2 policies.** The default `go2_moe_cts` turns on the spot at 0.99 rad/s on all
three simulators, so it plans and recovers like a robot that can spin
([round](../status/evidence/go2-moe-cts-walk-2026-12-23/README.md)). With
`legged_policy:=go2_himloco`, which cannot, the launch switches to forward curves by
itself. The lab-trained `go2_walk_r3` also turns, but drifts sideways and passed the
mission only 1/3 on Isaac
([round](../status/evidence/r52-go2-policy-2026-12-23/README.md)).

Where a robot cannot turn on the spot (Go2 with `go2_himloco`), or is
too long to turn beside walls (B2 in MuJoCo), its profile selects
`motion_model:=forward_arc`:

- Hybrid-A* plans forward-only curves (0.4 m radius for Go2, 0.5 m for
  B2) and checks the robot's footprint along them;
- the follower never spins or reverses;
- recovery clears the local costmap, then backs away 0.3 m at 0.25 m/s
  (else steps forward 0.3 m, both collision-checked), waits and replans;
  it never spins.

With its default policy the Go2 turns on the spot towards its route before
it walks (since January 1, 2027). Without that it walked an arc into the block
beside the nav_obstacle start and stopped on "collision ahead". Over the same 14
missions, 11 pass with it and 9 without
([round](../status/evidence/v13-go2-turn-first-2027-01-01/README.md)).

At a flat goal the Go2 also walks on to its closest approach, as on hills, instead
of stopping on entering the 0.15 m tolerance. 16 of 17 missions pass with it and
14 without; the median error at the second goal fell from 0.20 m to 0.10 m
([round](../status/evidence/v13-go2-flat-goal-stop-2027-01-01/README.md)).

Forward curves fixed the aborts beside that block for `go2_himloco`. Until
December 3 the recovery did not back up, and a Go2 stopped facing a wall
after a cancel could never replan; with the back-up Go2 passed 12/12 on
Gazebo, MuJoCo and Isaac ([round](../status/evidence/v4-escape-recovery-2026-12-03/README.md)).

**Measured** on the nav_obstacle mission (detour, cancel, resume, second
goal; [evidence](../status/evidence/p7-legged-navigation-2026-10-13/README.md)):

| Robot | MuJoCo | Isaac | Gazebo |
|---|---|---|---|
| Go2 | **3/3** (forward_arc) | 2/3 | **3/3** (forward_arc) |
| Go2 with go2_moe_cts (2026-12-23) | **3/3** | **3/3** | **3/3** |
| A1 | **3/3** | **3/3** | not available |
| B2 | 2/3 (forward_arc; the miss is 4 mm over the 0.30 m test) | 2/3 (2026-12-25) | not available |
| G1 | **3/3** | **3/3** (wider inflation, 2026-10-16; 2/3 before) | not available |

December 3, 2026, with the backing-away recovery: Go2 3/3 on each backend.
B2 on MuJoCo 3/3 after its goal tolerance went from 0.25 to 0.15 m; at
0.25 m it stopped on entering the circle and two goals ended 0.32 and
0.42 m off ([B2 round](../status/evidence/v4-b2-goal-tolerance-2026-12-03/README.md)).

Three goal seeds per cell. Passing goals end 0.01-0.23 m from truth. B2 and G1
needed minimum speeds of 0.4 and 0.3 m/s: below those their gaits stand
still (the G1's leg odometry then crept on in Isaac, so Nav2 declared
goals reached 0.5 m short). The G1's Isaac seed-3 abort came from a path
along a wall: with its global inflation widened to 0.8 m at cost scaling
2.0, it passes all three seeds in both simulators.

**Mapping.** `mode:=slam` runs slam_toolbox on the robot's laser scan, with
leg odometry as the only odometry. Over a 26 m loop through nav_obstacle
the slam pose stayed within 4.5-7.1 cm RMSE of truth for every walking
robot tried (A1, B2, G1 in MuJoCo; Go2, A1, G1 in Isaac; Go2 in Gazebo),
and the MuJoCo and Isaac maps put every wall cell on a real wall
([evidence](../status/evidence/p7-legged-slam-mapping-2026-10-13/README.md)).

```bash
scripts/slam_mapping_check.sh mujoco unitree_a1 nav_obstacle /path/to/out.json
```

## Navigation on generated terrain (experimental, 2026-12-18)

On open hills a 2D lidar sees only the ground. On a generated terrain in
`loc` and `nav` modes the launch therefore starts `terrain_localization`
(`terrain_localization:=auto`, the default):

- it matches each scan's ground hits to the terrain's known surface and
  publishes `map -> odom`; AMCL keeps running and reports `/amcl_pose`;
- between matches it corrects the position with the relative heights of four
  standing feet;
- it republishes `/scan` without the ground returns (the simulator scan
  is `/scan_raw`), so the costmaps see only objects that stand clear of
  the ground; steep slopes stay blocked on the terrain's map.

`terrain_localization:=filter` only filters and lets AMCL localize;
`false` leaves the scan and AMCL as on any map.

Use a slope limit the robot can walk:

- **15 degrees (the default):** A1, G1 and Go2.
- **25 degrees:** Go2 and B2. The gaits of the A1 and G1 stall
  uphill on slopes this steep.

For the 25 degree variant, generate a terrain on **Worlds & mapping -> Terrain**
with **Drivable slope limit** 25, or from the command line. Generate a terrain
again if you made it before December 25, 2026: its navigation map was mirrored
north-south.

```bash
python3 -m robot_lab_utils.terrain_generator --spec \
    docs/status/evidence/v4-terrain-nav-2026-12-18/generated_hills_legged.spec.json
ros2 launch robot_lab_bringup simulated_robot.launch.py \
    mode:=nav simulator:=isaac map_name:=generated_hills_legged robot_model:=unitree_go2 gui:=false
```

On generated terrain the Go2, A1 and B2 walk forward curves planned for their
whole body, and may stop up to 0.1 m beside a goal that leaves them little room.
`spin_in_place:=true` selects the earlier planner, which treats the robot as a
point.

| Robot | 25 degree map | 15 degree map |
|---|---|---|
| Go2 | 28/32 at tight goals, 6/6 at its own | 5/6 |
| A1 | 1/6 | 5/9 (Isaac 3/3, MuJoCo 2/6) |
| B2 | MuJoCo 7/9, Isaac 2/6 | not measured |
| G1 | 7/12 | 5/6 |

On MuJoCo the Go2 can stop up to 0.65 m from a goal about 0.3 m beside a blocked
slope; choose one with more room. The B2 can slide back after it stops on a
slope, mostly on Isaac; give it goals on level ground.
[Round](../status/evidence/v4-terrain-nav-moe-2026-12-25/README.md).

## Stairs (Go2, experimental, 2026-12-23)

The Go2's default policy, `go2_moe_cts`, climbs a straight flight of five 18 cm
steps and walks down the other side. It uses no camera, lidar or height map: it
feels the steps through its joints and IMU. `go2_himloco` does not climb these steps.

```bash
python3 scripts/run_with_launch.py --log run.log --warmup 25 --launch \
  "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=terrain_stairs \
   spawn_x:=-7.5 spawn_y:=-4.0" \
  -- python3 scripts/screen_stairs.py --hold-line --rise 0.18 --speed 0.6 --stop-x 0.4 --out stairs.json
```

- **Stop on the deck.** The top deck ends in a 0.9 m drop. `--stop-x` commands
  zero there; without it the robot walks off the end.
- **The check** reads the robot's true pose: all five steps climbed, no fall, and
  still standing at the end. It also records joint effort and foot contact.
- **Use a world with a 2D map** in `loc` mode, such as `terrain_stairs` (18 cm)
  or `terrain_stairs_low` (10 cm).
- **Up and down again:** `map_name:=terrain_stairs_over mode:=slam spawn_x:=-7.3`, and the
  screen options `--over --stop-x 5.9 --seconds 50`.

Measured, 18 cm steps at 0.6 m/s
([round](../status/evidence/go2-stairs-backends-2026-12-23/README.md)):

| Course | MuJoCo | Isaac | Gazebo |
|---|---|---|---|
| Up, then stop on the deck | 3/3 | 3/3 | 3/3 |
| Up and over | 3/3 | 3/3 | 3/3 |

On MuJoCo it also climbs at 0.4 and 0.8 m/s, and 10 cm steps
([round](../status/evidence/go2-stairs-moe-cts-2026-12-23/README.md)). The calf
joints reach their 23.4 N·m limit on the 18 cm steps, so a payload or a steeper
flight may fail.

## Safety contract

- Command timeout (0.5 s): commands expire to zero velocity; the policy
  stands.
- Stale joint/IMU state or trunk tilt beyond `legged_policy_fall_tilt_rad`
  (default 1.0 rad) latches **safe-stop** (unless a `legged_recovery_policy`
  takes over, or the policy itself is a get-up policy): the default standing pose is
  published until `ros2 service call /legged_policy/reset std_srvs/srv/Trigger '{}'`.
- Bridge side: target messages that are wrong-sized or non-finite are
  refused; command loss falls back to the default pose, never the last
  value.
- Stop/Space in the GUI still clears input state through the shared path.

## Getting up after a fall (Go2 and G1, experimental)

A get-up policy acts at any tilt. For it, lying on its side or back is the
starting state, so the tilt safe-stop does not apply; stale state still
stops it.

To recover from falls while walking, name a get-up policy in
`legged_recovery_policy`. Two are installed:

| Robot | Get-up policy | Walking policy it was tested with | Simulators |
|---|---|---|---|
| Go2 | `go2_get_up` (trained in the lab) | `go2_moe_cts` (the default) | MuJoCo, Isaac, Gazebo |
| G1 | `g1_get_up` ([g1-getup-rl](https://github.com/ovc24/g1-getup-rl), MIT) | `g1_robomimic_locomotion` | MuJoCo, Isaac |

This run knocks the Go2 over and checks that it gets up and walks again:

```bash
python3 scripts/run_with_launch.py --log run.log --warmup 3 --launch \
  "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=nav_empty \
   legged_recovery_policy:=go2_get_up spawn_y:=-4.5 \
   go2_perturbation_force_n:=800 go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2" \
  -- python3 scripts/screen_get_up.py --stand-height 0.32 --seconds 40 --drive 0.3
```

For the G1, use `robot_model:=unitree_g1_29dof
legged_policy:=g1_robomimic_locomotion legged_recovery_policy:=g1_get_up`,
`--stand-height 0.76` and `--seconds 50`. To start on the ground instead of
pushing, set the force to 0 and add `spawn_roll:=3.0` (Go2, on its back) or
`spawn_pitch:=1.5` (G1, on its front). The `go2_perturbation_*` arguments
push any robot on a legged policy.

What happens:

- **Fall:** past `legged_policy_fall_tilt_rad`, the get-up policy takes
  over. The G1 first goes limp until it lies still.
- **Hand-back:** after 1 s within 0.35 rad of upright, the walking policy
  resumes. The G1's legs must also be close to their standing pose.
- **Retry:** if the robot is still down after 5 s, the controller moves it to
  a retry pose for 0.8 s and the get-up policy starts again. This repeats
  until the robot is up. `/legged_policy/status` lists each switch and retry.
- **Your own get-up policy:** give its directory instead of a name. It must
  use the walking policy's timing and may drive fewer joints; the others hold
  the walking pose. The controller refuses to start if the two do not
  match. PD gains may differ, except on wheeled robots.
- **The screen:** `screen_get_up.py` judges fall and get-up from
  `/odom/ground_truth`. `--drive` then checks that the robot walks again.

Measured on a flat, empty floor (2026-12-24):

- **Go2:** up in all 18 falls, six per simulator, in 1.2–6.8 s, and walked
  again each time ([receipt](../status/evidence/go2-get-up-backends-2026-12-24/README.md)).
- **G1:** up in all 22 falls, in 3.5–21.8 s, and walked again each time. From
  its front it always needs one to three retries
  ([receipt](../status/evidence/g1-get-up-2026-12-24/README.md)).

On MuJoCo the get-up policy's joint gains now act at every physics step (2027-01-01). The G1 was
up in all 25 falls, usually in about 9.5 s, and in 27.9 s at worst
([receipt](../status/evidence/r12-g1-get-up-contacts-2027-01-01/README.md)).

### Feet that hold on a slope (MuJoCo)

With MuJoCo's default contacts a loaded foot creeps downhill. The A1, B2, Go2 and G1 therefore use
stiffer contacts (`mujoco_sticking_contacts: true` in `robots.yaml`). To change it for one launch, add
`mujoco_sticking_contacts:=false` (or `true` for another robot with a walking policy).

## Berkeley Humanoid Lite (MuJoCo)

The Berkeley Humanoid Lite walks with its own controller, in MuJoCo `loc` mode only:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py mode:=loc simulator:=mujoco \
  map_name:=nav_empty robot_model:=berkeley_humanoid_lite_sim
```

Drive it from the GUI Drive panel or on `/key_vel`.

- **The default policy** is `bhl_firefighter_f3`, an open-source fine-tune (MIT) of the
  upstream checkpoint. It turns on the spot both ways; the upstream one stops turning after
  about two seconds.
- **`lab_adapter.yaml`** in the policy directory holds the lab's command corrections: a yaw
  servo, because the network ignores turns below about 0.35 rad/s, and a 1.4 × forward scale,
  because it walks at about 70 % of the command.
- **Another policy:** `bhl_policy_dir:=<directory>`, or `bhl_policy_dir:=vendor` for the
  upstream checkpoint.

Measured in MuJoCo (2026-12-23): it held ±0.3 rad/s turns for 60 s and three 0.25 m/s
walks for 40 s. It fell once in 17 walk starts, curves left by about 0.05 rad/s on a straight
walk, and barely moves backwards. Use `bhl_policy_dir:=vendor` if you need reverse.
[Receipt](../status/evidence/r53-bhl-fork-policy-2026-12-23/README.md). Since 2027-01-02 softer start
gains should prevent that fall; [the live round is pending](../status/evidence/r53-bhl-start-sway-2027-01-02/README.md).

## MuJoCo Playground robots (MuJoCo, Display)

Five robots walk with the joystick policies that MuJoCo Playground publishes:
`policy_playground_apollo`, `policy_playground_berkeley_humanoid`, `policy_playground_go1`,
`policy_playground_g1` and `policy_playground_booster_t1`. Install them once:

```bash
python3 scripts/provision_extension_assets.py --kind robots --source mujoco_playground
```

Then start one, and drive it from the GUI Drive panel or on `/key_vel`:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py mode:=display simulator:=mujoco \
  map_name:=none robot_model:=policy_playground_booster_t1 enable_native_locomotion:=true
```

- **Best at walking slowly:** Booster T1, Apollo and Berkeley Humanoid.
- **Apollo** steps about 0.8 m forward when it starts. Keep that space free.
- **G1** drifts forward at 0.13 m/s with no command.
- **Go1** needs about 0.25 m/s or more, and turns well only while walking.

The policies read the simulator's true base velocity, which a real robot cannot. They have not
been tested with SLAM, Nav2, terrain or pushes.
[Receipt](../status/evidence/r36-playground-policies-2026-12-23/README.md).

## Adam Lite and Fourier N1 with their vendors' policies (MuJoCo, Display)

```bash
python3 scripts/provision_native_motion.py --robot all --download
```

This installs `policy_pnd_adam_lite` and `policy_fourier_n1`. It also installs a driving soccer
robot and two flying drones, which [native controls](native-controls.md#soccer-robot-and-drones)
describes. Start them like the Playground robots above.

- **Adam Lite** steps about half a metre forward when it starts, walks at 60 to 70 % of the
  commanded speed and turns at about half.
- **Fourier N1** follows forward commands closely and turns slightly slower than asked.

[Receipt](../status/evidence/r36-native-motion-2026-12-23/README.md).

## Spot and ANYmal B/C with NVIDIA's policies (MuJoCo, Display)

```bash
python3 scripts/provision_isaaclab_locomotion.py --robot all --download
```

This installs `policy_isaaclab_spot`, `policy_isaaclab_anymal_b` and `policy_isaaclab_anymal_c`.
The policy files are downloaded from NVIDIA and have no licence file of their own, so do not
redistribute them. Start the robots like the Playground robots above.

- **ANYmal C** follows commands best.
- **ANYmal B** hardly turns on the spot. Turn while walking.
- **Spot** ignores sideways commands and speeds around 0.12 m/s. Use 0.25 m/s or more. It drifts
  to the left while walking.
- Both ANYmals spawn facing −x.

[Receipt](../status/evidence/r36-isaaclab-policies-2026-12-23/README.md).

## Barkour, OP3 and ToddlerBot (MuJoCo, Display)

```bash
python3 scripts/provision_lab_locomotion.py --robot all --download
python3 scripts/provision_toddlerbot_locomotion.py --download
```

The first command installs `policy_lab_barkour_v0`, `policy_lab_barkour_vb` and `policy_lab_op3`.
Their policies were trained in this lab and are in the repository. The second installs
`policy_toddlerbot_2xc` and `policy_toddlerbot_2xm`. Their policy is downloaded from the ToddlerBot project and has no licence
file of its own, so do not redistribute it. Start the robots like the Playground robots above.

- **Barkour v0 and vB** follow walking, sideways and turning commands. Use 0.25 m/s or more: at
  0.12 m/s v0 stands still and vB hardly reverses.
- **OP3** walks up to about 0.5 m/s and turns. It hardly moves sideways.
- **ToddlerBot 2XC** walks at up to 0.1 m/s and curves to the right. Walk or turn, not both.
- **ToddlerBot 2XM** uses the 2XC's policy, because the project publishes none for the 2XM. It
  behaves like the 2XC ([results](../status/evidence/r36-toddlerbot-2xm-2026-12-26/README.md)).

[Receipt](../status/evidence/r36-last-walkers-2026-12-24/README.md).

## Cassie (MuJoCo, Display)

```bash
python3 scripts/provision_cassie_locomotion.py --download
```

This installs `policy_agility_cassie`: the MuJoCo Menagerie model with a walking policy from Oregon
State's [apex](https://github.com/osudrl/apex) project (MIT). Start it like the Playground robots above.

- **Commands.** Forward up to 1.0 m/s, backward up to 0.3 m/s, turning up to 0.4 rad/s. It cannot
  move sideways.
- **Standing.** It steps in place at zero speed. It has no standing mode.
- **Step rate.** It steps at rate 1.5 of the project's 1 to 2. In
  [probes](../status/evidence/r36-cassie-2026-12-26/step-rate/README.md) this took harder shoves than
  rate 1.0 and stayed up on a slippery floor (friction 0.3). It reverses at 0.25 m/s when told 0.3.
- **Turning.** The policy itself only walks straight. The controller turns the heading in which the
  policy sees its own motion, and the robot follows.
- **Joints.** Only the ten motors are driven. The leg springs and the tarsus joints are passive.
- **True velocity.** The policy reads the simulator's true base velocity, which a real robot has to
  estimate.

It passed three of three [screen rounds](../status/evidence/r36-cassie-2026-12-26/README.md).

## Limits (read before trusting it)

The walks above are flat-ground velocity screens; the navigation results
are one seeded mission per cell on one flat map. These remain unqualified
(task ledger R5.2 and R3.6):

- terrain other than the measured flights; fall recovery beyond the flat-floor Go2 and G1 runs above;
- mapping beyond the one measured loop;
- navigation beyond the cells measured above.

Known limits:

- `go2_himloco` does not turn on the spot, so the launch gives Nav2 forward curves with it.
- Getting up can take several attempts, up to 22 s for the G1. In an offline
  simulation the Go2 also got up beside a wall, in a corner, beside a block, on stairs and on a slope,
  40 of 40 falls each. The G1 managed 37, 30, 32, 25 and 7 of 40, so do not count on it on a slope
  of more than about 7 degrees
  ([results](../status/evidence/r52-get-up-obstacles-2027-01-02/README.md)). Live falls there are
  still to come.
- B2 can slide back after it stops on a slope, mostly in Isaac. On flat ground it stands
  (2026-12-25; in October it kept drifting there).
- Only Go2's description has the ros2_control block Gazebo needs.
- On PyBullet the policies run since 2027-01-01 at a 500 Hz physics rate (the G1 at 1000 Hz), for mapping and navigation
  (`mode:=slam` or `nav`). In [24 missions](../status/evidence/r12-pybullet-clock-2027-01-01/README.md#results) the Go2, A1 and B2
  pass 14 of 18. The G1 crept forward at 500 Hz and passed none of 12; at 1000 Hz it
  [passes 6 of 12](../status/evidence/r12-pybullet-g1-rate-2027-01-01/README.md#results), and 10 of 12 since it
  [steps back to its goal while it turns there](../status/evidence/r12-g1-goal-hold-2027-01-01/README.md#results) (`hold_speed`, 2027-01-02). Policies that read terrain heights stay on MuJoCo.
- Hardware has no actuation path for these policies; the launch rejects them.

Pure-logic contracts live in
`src/robot_lab_adapter/test/test_r5_2_legged_policy.py` (fast tier): policy
loading and bindings, observation/history math against each pinned input
width, PD targets, command clamping and the MuJoCo PD bridge.
