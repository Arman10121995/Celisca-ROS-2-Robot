# Walking policies on PyBullet

**Status:** implemented; 15 of 24 missions pass. This round ran with a clock fault.
[Round 2](../r12-pybullet-clock-2027-01-01/README.md#results) repeated it (14 of 24), and its numbers are the ones in the support matrix.

Until now a robot with a walking policy could only be looked at on PyBullet: the launch rejected the policy there, so the
Go2, A1, B2, G1 and Go2W had no walking, mapping or navigation on that simulator.

## What was added

- `robot_lab_pybullet/joint_pd.py` applies the policy's joint targets as PD torques at every physics step, limited by
  the joint efforts. The gains travel with the targets, as on MuJoCo since the G1's get-up fix.
- The velocity term is solved implicitly. An explicit one shakes the light lower legs at these step sizes.
- The robot and the ground get friction 1, the value the policies were trained near. Bullet's default is 0.5 for each
  and it multiplies the two, which leaves 0.25. A ground that declares its own value below 1 keeps it.
- The launch runs these robots at 500 Hz instead of 200 Hz. At 200 Hz the Go2 walked 0.21 m/s at a command of 0.4 and
  sank to 0.21 m; at 500 Hz it reaches 0.30 m/s and stays above 0.30 m.
- Maps and navigation (`slam`, `nav`) are now offered on PyBullet for robots with a walking policy, in the launch and the
  GUI. The Go2W keeps its one walking mode (`loc`).

Policies that read terrain heights stay on MuJoCo.

## Offline check

`walk_probe.py` runs the deployed policy code on the robot's own model, six seconds per command (`offline.json`). No
command made a robot fall, on flat ground or walking up 15 degrees. Mean speeds at 500 Hz:

| Robot | 0.4 m/s | 0.6 m/s | -0.3 m/s | 0.3 m/s sideways | turn 0.8 / -0.8 rad/s | 0.4 / 0.6 m/s up 15 degrees |
|---|---|---|---|---|---|---|
| Go2 | 0.30 | 0.50 | -0.31 | 0.24 | 0.76 / -0.78 | 0.36 / 0.57 |
| A1 | 0.35 | 0.54 | -0.18 | 0.21 | 0.51 / -0.37 | 0.32 / 0.54 |
| B2 | 0.11 | 0.45 | -0.21 | 0 | 0.51 / -0.60 | 0.26 / 0.60 |
| G1 | 0.40 | 0.57 | -0.14 | 0.20 | 0.77 / -0.73 | 0.33 / 0.39 |
| Go2W | 0.33 | 0.47 | -0.16 | 0.20 | not run | 0.27 / 0.36 |

The B2 hardly moves below 0.5 m/s and not at all sideways. It does so on the other simulators too; that is the policy.

## The round and its rules, fixed before it ran

`run_all.sh`: the walking screen (`scripts/legged_motion_screen.py`) for all five robots, then 24 missions with the Go2,
A1, B2 and G1 (`cells.txt`): three on the flat `nav_obstacle` and three on `generated_hills_legged` (up to 15 degrees) each. The goals
are ones already driven on another simulator; the G1's second and third flat goals are the Go2's.

1. A mission passes when the script passes, both goals are within 0.25 m of the true position and the stop takes less
   than 1.0 s.
2. Each robot and map enters the support matrix as measured: 3 of 3 is a pass, 1 or 2 is mixed, 0 is a failure.
3. The launch keeps offering a robot on PyBullet only if it finishes its walking screen without falling and passes at
   least one mission (the Go2W: the screen alone).
4. No setting is changed between missions, and every run counts.

**Corrections while the round ran:**

- `run_all.sh` did not name the Go2W's policy, and in localization the launch asks for it. Its screen therefore shows
  only the display hold, in which the robot lay on its side, and says nothing about rule 3.
- The bridge's clock stamps were cut instead of rounded, so the policy missed 20 to 24 % of its ticks and ran twice at
  the next one. This round is recorded as it ran. [Round 2](../r12-pybullet-clock-2027-01-01/README.md) repeats it with
  rounded stamps, with three walking screens of the Go2W.

## Results

January 1, 2027. 15 of 24 missions pass. The G1 fell once, in its first hill mission (after 83 s, on the way to goal B); no
other robot fell. The missed goals of the A1, B2 and Go2 were 0.25 to 0.32 m off.

| Robot | Flat (`nav_obstacle`) | Hills up to 15° |
|---|---|---|
| A1 | 3 of 3 | 2 of 3 |
| B2 | 3 of 3 | 2 of 3 |
| Go2 | 2 of 3 | 2 of 3 |
| G1 | 1 of 3 | 0 of 3 |

Walking screens, 8 s per command (the screen asks for 70 % of the commanded distance):

| Robot | Forward | Turn | Verdict |
|---|---|---|---|
| A1 | 75 % at 0.4 m/s | 99 % | pass |
| B2 | 76 % at 0.6 m/s | 97 % | pass |
| Go2 | 68 % at 0.4 m/s | 95 % | fail, no fall |
| G1 | 9 % at 0.4 m/s | 89 % | fail, no fall |
| Go2W | invalid, see the corrections | | repeated in round 2 |

All missions (errors in m against the true position, stop in s):

| Robot | Map and run | Goal A | Goal B | Stop | Verdict | Nav2 |
|---|---|---|---|---|---|---|
| unitree_go2 | nav_obstacle 1 | 0.12 | 0.16 | 0.12 | pass | succeeded/succeeded |
| unitree_b2 | nav_obstacle 1 | 0.16 | 0.12 | 0.28 | pass | succeeded/succeeded |
| unitree_a1 | nav_obstacle 1 | 0.05 | 0.14 | 0.32 | pass | succeeded/succeeded |
| unitree_g1_29dof | nav_obstacle 1 | 0.25 | 0.21 | 0.80 | fail | succeeded/succeeded |
| unitree_go2 | generated_hills_legged 1 | 0.05 | 0.29 | 0.10 | fail | succeeded/succeeded |
| unitree_b2 | generated_hills_legged 1 | 0.19 | 0.14 | 0.32 | pass | succeeded/succeeded |
| unitree_a1 | generated_hills_legged 1 | 0.05 | 0.12 | 0.20 | pass | succeeded/succeeded |
| unitree_g1_29dof | generated_hills_legged 1 | 0.31 | 3.61 | 1.02 | fail | succeeded/aborted |
| unitree_go2 | nav_obstacle 2 | 0.08 | 0.21 | 0.10 | pass | succeeded/succeeded |
| unitree_b2 | nav_obstacle 2 | 0.12 | 0.13 | 0.22 | pass | succeeded/succeeded |
| unitree_a1 | nav_obstacle 2 | 0.06 | 0.04 | 0.50 | pass | succeeded/succeeded |
| unitree_g1_29dof | nav_obstacle 2 | 0.20 | 0.12 | 0.92 | pass | succeeded/succeeded |
| unitree_go2 | generated_hills_legged 2 | 0.15 | 0.20 | 0.12 | pass | succeeded/succeeded |
| unitree_b2 | generated_hills_legged 2 | 0.32 | 0.13 | 0.26 | fail | succeeded/succeeded |
| unitree_a1 | generated_hills_legged 2 | 0.04 | 0.28 | 0.40 | fail | succeeded/succeeded |
| unitree_g1_29dof | generated_hills_legged 2 | 0.27 | 0.32 | 8.02 | fail | succeeded/succeeded |
| unitree_go2 | nav_obstacle 3 | 0.11 | 0.25 | 0.12 | fail | succeeded/succeeded |
| unitree_b2 | nav_obstacle 3 | 0.20 | 0.21 | 0.28 | pass | succeeded/succeeded |
| unitree_a1 | nav_obstacle 3 | 0.08 | 0.13 | 0.42 | pass | succeeded/succeeded |
| unitree_g1_29dof | nav_obstacle 3 | 0.15 | 0.15 | 1.30 | fail | succeeded/succeeded |
| unitree_go2 | generated_hills_legged 3 | 0.02 | 0.15 | 0.14 | pass | succeeded/succeeded |
| unitree_b2 | generated_hills_legged 3 | 0.13 | 0.06 | 0.24 | pass | succeeded/succeeded |
| unitree_a1 | generated_hills_legged 3 | 0.02 | 0.22 | 0.26 | pass | succeeded/succeeded |
| unitree_g1_29dof | generated_hills_legged 3 | 0.30 | 0.30 | 1.30 | fail | succeeded/aborted |

The Go2's third flat run missed by 4 mm (0.254 m), the G1's first by 3 mm (0.253 m).

**By rule 3** the Go2, A1, B2 and G1 stay available on PyBullet. The Go2W waits for its screens in round 2.

**The G1 walks forward far too slowly here**, 9 % of the commanded distance, while the same policy on the same Bullet
settings reaches 0.40 m/s offline. In the missions it does follow its commands. The search for the difference is in
[round 2](../r12-pybullet-clock-2027-01-01/README.md#the-g1s-slow-walking-screen).
