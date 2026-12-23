# Model-matched legged policies (rl_sar): implementation and limits

Documentation updated October 13, 2026 against master. Read
[current status](../status/CURRENT_STATUS.md) first. This tutorial
describes an **experimental** operator path. Flat-ground walks on
`/cmd_vel` are measured for each robot and backend listed below
([evidence](../status/evidence/p7-rl-sar-mujoco-walk-2026-10-12/README.md)).
Navigation and slam mapping are measured on one obstacle world per robot
and backend (2026-10-13). Terrain and push recovery are not qualified.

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
| `go2_himloco` | `unitree_go2` | 12 | 270 (6-frame history) | Flat-ground velocity policy |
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
`scripts/provision_rl_sar_policies.py`.

## Run

Localization mode, simulation only. MuJoCo (opt-in):

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=42   # unused domain; see the Go2 tutorial
ros2 launch robot_lab_bringup simulated_robot.launch.py \
    mode:=loc simulator:=mujoco map_name:=nav_empty \
    robot_model:=unitree_go2 legged_policy:=go2_himloco gui:=false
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
- the result is published on `/leg_odometry`, and the EKF uses it as
  `odom0`. AMCL then corrects the drift against the map.

On a 9 m walk the leg odometry ends 1.3-7.1% of the distance from truth.

**Navigation.** Regulated Pure Pursuit drives the policy through
`/cmd_vel`. The per-robot overlays in
`src/robot_lab_navigation/config/robots/` set the footprints, a minimum
speed each gait actually walks at, and no turn ramp (a gait that ignores
0.1 rad/s would never start turning). Go2 does not rotate to the goal
heading, because himloco cannot turn on the spot in MuJoCo or Gazebo.

To make the Go2 turn on the spot, select the lab-trained policy with
`legged_policy:=$PWD/docs/status/evidence/training-2026-10-19/go2_walk_r3/policy
spin_in_place:=true`. It turns at 0.85-0.97 rad/s on all three simulators but
drifts sideways at about 0.11 m/s meanwhile. The nav_obstacle mission passed
3/3 on MuJoCo and Gazebo and 1/3 on Isaac, so himloco stays the default
([round](../status/evidence/r52-go2-policy-2026-12-23/README.md)).

Where a robot cannot turn on the spot (Go2 in MuJoCo and Gazebo), or is
too long to turn beside walls (B2 in MuJoCo), its profile selects
`motion_model:=forward_arc`:

- Hybrid-A* plans forward-only curves (0.4 m radius for Go2, 0.5 m for
  B2) and checks the robot's footprint along them;
- the follower never spins or reverses;
- recovery clears the local costmap, then backs away 0.3 m at 0.25 m/s
  (else steps forward 0.3 m, both collision-checked), waits and replans;
  it never spins.

This fixed the aborts beside the block at the nav_obstacle start. Until
December 3 the recovery did not back up, and a Go2 stopped facing a wall
after a cancel could never replan; with the back-up Go2 passed 12/12 on
Gazebo, MuJoCo and Isaac ([round](../status/evidence/v4-escape-recovery-2026-12-03/README.md)).

**Measured** on the nav_obstacle mission (detour, cancel, resume, second
goal; [evidence](../status/evidence/p7-legged-navigation-2026-10-13/README.md)):

| Robot | MuJoCo | Isaac | Gazebo |
|---|---|---|---|
| Go2 | **3/3** (forward_arc) | 2/3 | **3/3** (forward_arc) |
| A1 | **3/3** | **3/3** | not available |
| B2 | 2/3 (forward_arc; the miss is 4 mm over the 0.30 m test) | not run (drifts) | not available |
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
- it republishes `/scan` without the ground returns (the simulator scan
  is `/scan_raw`), so the costmaps see only objects that stand clear of
  the ground; steep slopes stay blocked on the terrain's map.

`terrain_localization:=filter` only filters and lets AMCL localize;
`false` leaves the scan and AMCL as on any map.

Use a slope limit the robot can walk. The default generated map blocks
slopes over 15 degrees, which traps the Go2's footprint between blocked
cells; generate a legged variant on **Worlds & mapping -> Terrain** with
**Drivable slope limit** 25, or from the command line:

```bash
python3 -m robot_lab_utils.terrain_generator --spec \
    docs/status/evidence/v4-terrain-nav-2026-12-18/generated_hills_legged.spec.json
ros2 launch robot_lab_bringup simulated_robot.launch.py \
    mode:=nav simulator:=isaac map_name:=generated_hills_legged robot_model:=unitree_go2 gui:=false
```

Measured on `generated_hills_legged`: Go2 7/9 (Isaac, MuJoCo, Gazebo), A1
5/6, G1 1/6 (it falls on the hills), B2 0/3 (its planner finds no path
beside blocked patches). [Round](../status/evidence/v4-terrain-nav-2026-12-18/README.md).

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

## Getting up after a fall (Go2, MuJoCo, experimental)

A policy trained on a get-up task (`get_up`, `get_up_roll` in its
`source.json`) acts at any tilt. For it, lying on its side or back is the
starting state, so the tilt safe-stop does not apply; stale state still
stops it.

To recover from falls while walking, give the walking policy a get-up
policy:

```bash
python3 scripts/run_with_launch.py --log run.log --warmup 3 --launch \
  "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=nav_empty \
   legged_policy:=go2_himloco \
   legged_recovery_policy:=/workspace/molar/robot_lab_runtime/training/go2_get_up_roll_r2/policy \
   go2_perturbation_force_n:=200 go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2" \
  -- python3 scripts/screen_get_up.py --stand-height 0.32 --seconds 40 --drive 0.3
```

What happens:

- **Fall:** past `legged_policy_fall_tilt_rad`, the get-up policy takes
  over.
- **Hand-back:** after 1 s within 0.35 rad of upright, the walking policy
  resumes. `/legged_policy/status` lists each switch.
- **Compatibility:** the two policies must share joints, timing and PD
  gains, or the controller refuses to start.
- **The screen:** `screen_get_up.py` judges fall and get-up from
  `/odom/ground_truth`. `--drive` then checks that the robot walks again.

[Measured runs](../status/evidence/go2-get-up-roll-r2-2026-11-17/README.md):

- up again in 2.7 s after 200 N and 400 N pushes;
- placed side and back starts: up in 0.5 s and 1.4 s.

## Limits (read before trusting it)

The walks above are flat-ground velocity screens; the navigation results
are one seeded mission per cell on one flat map. These remain unqualified
(task ledger R5.2 and R3.6):

- terrain; fall recovery beyond the MuJoCo Go2 runs above;
- mapping beyond the one measured loop;
- navigation beyond the cells measured above.

Known limits:

- Go2 himloco does not turn on the spot in MuJoCo or Gazebo. A
  navigation stack that needs in-place rotation would stall there.
- B2 overshoots and drifts in Isaac.
- Only Go2's description has the ros2_control block Gazebo needs.
- PyBullet and hardware have no actuation path for these policies; the
  launch rejects them.

Pure-logic contracts live in
`src/robot_lab_adapter/test/test_r5_2_legged_policy.py` (fast tier): policy
loading and bindings, observation/history math against each pinned input
width, PD targets, command clamping and the MuJoCo PD bridge.
