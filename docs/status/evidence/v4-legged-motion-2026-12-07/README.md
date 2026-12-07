# V4: walking and turning screens for the legged policy robots (December 7, 2026)

**Status: implemented, experimental. Before the trim, only G1 passed (MuJoCo and
Isaac). With the trim on, the legged Nav2 mission passed 18/18. A1 and Go2 turned in place at 0.05–0.33 of a 0.5 rad/s command. A
new yaw-rate trim in the legged policy controller brings A1 to 0.98 on both
backends and every robot's arc heading to 0.96–1.02. Go2 still cannot turn on
the spot, which is the policy limit already recorded in November. B2 passes in Isaac at its
0.5 m/s floor and falls just short in MuJoCo (forward 0.69).**

## Protocol

`scripts/legged_motion_screen.py` (new) runs one robot on one backend:

- **Launch.** `simulated_robot.launch.py mode:=slam map_name:=nav_empty
  gui:=false`. The policies walk only in loc/slam modes.
- **Settle.** Wait until truth height varies less than 3 mm over 1 s, at least
  5 s of simulation in.
- **Phases.** `/cmd_vel` drives these phases, each timed in simulated seconds:
  - forward 0.3 m/s for 8 s, then stop 3 s;
  - turn in place 0.5 rad/s for 8 s, then stop 3 s;
  - arc at 0.25 m/s and 0.3 rad/s for 8 s, then stop 3 s.
  - `--forward` and `--turn` change the forward and turn speeds; the arc
    scales with them.
- **Measured from `/odom/ground_truth`:**
  - forward: distance along the start heading over the commanded distance;
  - turn: summed yaw over the commanded yaw;
  - arc: path length and yaw, each over its command;
  - every phase: maximum roll/pitch;
  - stops: drift.
- **Pass.** Every ratio is within 0.7–1.3, and roll and pitch stay below
  0.6 rad.
- **Cells.** A1 and B2 run on MuJoCo and Isaac, Go2 on MuJoCo, Isaac and
  Gazebo, and G1 on MuJoCo and Isaac: the backends where each policy walks.

## Rounds

1. **`run_round.sh`, 0.3 m/s and 0.5 rad/s.** Only G1 passed, on both
   backends.
2. **`run_round2.sh`, commands adjusted.**
   - B2 ran at 0.5 m/s, since its navigation floor is 0.4 m/s and 0.3 m/s left
     it in place (forward 0.02 in MuJoCo).
   - A1 and Go2 turned at 1.0 rad/s.
   - **Finding:** A1 turns at 1.0 rad/s (0.86–0.89) but barely at 0.5. That
     is a weak response to small commands, not an inability to turn.
3. **`run_round3.sh`, the yaw-rate trim** (below), back at 0.5 rad/s. B2
   stays at 0.5 m/s.

## Results

Columns are ratios of the command, except tilt (rad) and stop drift (m, the
largest of the three stops). The A1 and Go2 `turn10` rows turn at 1.0 rad/s
and arc at 0.6 rad/s.

| Cell | Forward m/s | Forward | Turn | Arc path / yaw | Tilt | Stop drift | Screen |
|---|---|---|---|---|---|---|---|
| unitree_a1-mujoco | 0.3 | 0.71 | 0.10 | 0.70 / 0.83 | 0.11 | 0.10 | fail |
| unitree_a1-mujoco-turn10 | 0.3 | 0.71 | 0.86 | 1.02 / 1.06 | 0.12 | 0.10 | pass |
| **unitree_a1-mujoco-trim** | 0.3 | 0.72 | **0.98** | 0.94 / 1.01 | 0.13 | 0.10 | **pass** |
| unitree_a1-isaac | 0.3 | 0.90 | 0.33 | 0.97 / 1.04 | 0.08 | 0.12 | fail |
| unitree_a1-isaac-turn10 | 0.3 | 0.89 | 0.89 | 1.04 / 1.00 | 0.07 | 0.14 | pass |
| **unitree_a1-isaac-trim** | 0.3 | 0.89 | **0.98** | 0.97 / 1.01 | 0.07 | 0.12 | **pass** |
| unitree_go2-mujoco | 0.3 | 0.77 | 0.26 | 0.90 / 0.75 | 0.06 | 0.02 | fail |
| unitree_go2-mujoco-turn10 | 0.3 | 0.77 | 0.44 | 0.89 / 0.61 | 0.08 | 0.05 | fail |
| unitree_go2-mujoco-trim | 0.3 | 0.77 | 0.55 | 0.88 / **0.96** | 0.07 | 0.03 | fail |
| unitree_go2-isaac | 0.3 | 0.95 | 0.06 | 1.00 / 0.67 | 0.11 | 0.06 | fail |
| unitree_go2-isaac-turn10 | 0.3 | 0.95 | 0.07 | 1.03 / 0.71 | 0.10 | 0.06 | fail |
| unitree_go2-isaac-trim | 0.3 | 0.95 | 0.10 | 1.01 / **0.96** | 0.11 | 0.07 | fail |
| unitree_go2-gazebo | 0.3 | 0.83 | 0.05 | 0.96 / 0.68 | 0.10 | 0.07 | fail |
| unitree_go2-gazebo-turn10 | 0.3 | 0.81 | 0.06 | 0.97 / 0.66 | 0.08 | 0.06 | fail |
| unitree_go2-gazebo-trim | 0.3 | 0.80 | 0.10 | 0.97 / **0.97** | 0.09 | 0.07 | fail |
| unitree_g1_29dof-mujoco | 0.3 | 0.73 | 0.97 | 0.92 / 0.93 | 0.10 | 0.06 | pass |
| unitree_g1_29dof-isaac | 0.3 | 0.79 | 0.88 | 0.86 / 0.81 | 0.09 | 0.05 | pass |
| unitree_b2-mujoco | 0.3 | 0.02 | 0.85 | 0.38 / 1.02 | 0.04 | 0.04 | fail |
| unitree_b2-mujoco-fwd05 | 0.5 | 0.67 | 0.81 | 0.60 / 1.25 | 0.05 | 0.03 | fail |
| unitree_b2-mujoco-trim-fwd05 | 0.5 | 0.69 | 0.98 | 0.68 / 1.02 | 0.05 | 0.03 | fail |
| unitree_b2-isaac | 0.3 | 0.23 | 0.97 | 0.78 / 1.18 | 0.10 | 0.02 | fail |
| unitree_b2-isaac-fwd05 | 0.5 | 0.73 | 0.97 | 0.80 / 1.17 | 0.11 | 0.05 | pass |
| **unitree_b2-isaac-trim-fwd05** | 0.5 | 0.72 | 1.00 | 0.79 / 1.00 | 0.10 | 0.04 | **pass** |

No robot fell, and every tilt stayed at or below 0.13 rad.

## The yaw-rate trim (implemented, experimental)

The fix is a new `YawRateTrim` in `robot_lab_adapter/legged_policy.py`, used
by `legged_policy_controller.py`.

- **Feedback.** The yaw command handed to the policy is raised by
  `gain · ∫(command − measured) dt`. The measured world yaw rate comes from
  the IMU quaternion and gyro.
- **Saturation.** The trimmed command is held within the policy's command
  limit (1.0 rad/s), and the integral stops at that limit, so it does not
  wind up.
- **Reset.** The integral resets when the yaw command is zero or changes
  sign.
- **Configuration.** Gains are per policy in `YAW_RATE_TRIM`: 2/s for
  `a1_legged_gym`, `go2_himloco` and `b2_robot_lab`. The node parameter
  `yaw_rate_trim_gain` overrides it, and 0 turns the trim off. G1 uses its
  own controller and is unchanged.
- **Status.** `/legged_policy/status` reports the gain and the yaw command
  the policy received.
- **Tests.** Unit tests cover an under-turning plant, a robot that cannot
  turn, a reversal or stop, and the world-rate transform.

Effect at the first round's commands:

- **A1:** turns 0.10 → 0.98 (MuJoCo) and 0.33 → 0.98 (Isaac).
- **Arcs:** arc yaw reaches 0.96–1.02 on every backend. Go2 was at
  0.67–0.75. B2 had overshot to 1.17–1.18 in Isaac and is now at 1.00.
- **Go2 in place:** the trim sits at the 1.0 rad/s limit and still gets only
  0.10–0.55. The HIMLoco policy does not turn on the spot, as recorded in
  November. Its navigation already uses forward arcs.
- **B2 in MuJoCo:** forward reaches 0.67–0.69 at 0.5 m/s. That is a speed
  shortfall the trim does not address.

## Navigation check

The trim also acts when Nav2 turns, so this runs the legged mission with it
on (`run_nav_check.sh`):

- **Mission.** The November 22 and December 3 protocol: `sim_nav_mission.sh`
  on `nav_obstacle` with `--base base --max-yaw-error-deg 0`. It runs goal
  A, cancel and resume, then goal B near an obstacle. Each goal must end
  within 0.30 m of truth.
- **Cells.** Seeds 1–3, one run each.

| Robot | Backend | Seeds 1–3 | Resumed goal A, m | Goal B, m |
|---|---|---|---|---|
| A1 | MuJoCo | 3/3 | 0.07–0.10 | 0.02–0.14 |
| A1 | Isaac | 3/3 | 0.12–0.23 | 0.02–0.15 |
| Go2 | Gazebo | 3/3 | 0.05–0.11 | 0.12–0.19 |
| Go2 | MuJoCo | 3/3 | 0.06–0.12 | 0.19–0.25 |
| Go2 | Isaac | 3/3 | 0.08–0.11 | 0.11–0.27 |
| B2 | MuJoCo | 3/3 | 0.09–0.14 | 0.13–0.16 |

18/18. That matches the earlier rounds without the trim:

- A1 6/6 on November 22;
- Go2 12/12 on December 3;
- B2 3/3 on December 3.

The 18 reports are indexed (`mission-batch.yaml`, source hashes at
`0d8eee09`): the index now holds 874 records, and the matrix stays at 366
cells, all re-measured.

## Limits

- One run per screen cell, on flat `nav_empty`; navigation check one run per seed.
- The trim gain is one value for three policies. It was chosen and screened
  here, with no sweep.
- Go2 turning on the spot and B2's MuJoCo forward speed remain policy limits.
  Fixing them needs retraining (GPU).

## Files

- `run_round.sh`, `run_round2.sh`, `run_round3.sh`, `run_nav_check.sh`:
  the rounds.
- `progress*.txt`: exit codes.
- `<robot>-<sim>[-variant].json`: one report per cell.
- `nav/`: the navigation check reports.
- `runtime-sha256.txt`: hashes of the launch logs in
  `robot_lab_runtime/v4-legged-motion-20261207`.
