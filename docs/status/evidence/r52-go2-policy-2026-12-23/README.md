# R5.2 / I13: which Go2 walk policy to drive with (December 23, 2026)

**Status: measured, no default changed.** The vendor policy `go2_himloco` stays the Go2's default. The lab-trained
`go2_walk_r3` (trained October 19) turns in place, which himloco does not, and is available as a launch option. It
passed the Nav2 mission 3/3 on MuJoCo, 3/3 on Gazebo and **1/3 on Isaac**.

The robot was at its source mass on MuJoCo and Isaac (the P9 rounds of the same day).

## Drive screens (`run_screens.sh`)

One run per cell, simulator truth, `nav_empty`. Speeds in m/s and rad/s.

| Phase (command) | MuJoCo himloco / r3 | Isaac himloco / r3 | Gazebo himloco / r3 |
|---|---|---|---|
| Straight, vx (0.4) | 0.359 / 0.362 | 0.380 / 0.332 | 0.365 / 0.358 |
| Left arc, wz (0.5) | 0.507 / 0.421 | 0.508 / 0.406 | 0.516 / 0.408 |
| Right arc, vx (0.4) | 0.319 / 0.281 | 0.327 / 0.257 | 0.320 / 0.282 |
| Tight left, wz (1.5) | 0.687 / 0.915 | 0.620 / 0.884 | 0.720 / 0.910 |
| Turn in place, wz (1.0) | 0.366 / **0.968** | 0.001 / **0.851** | 0.007 / **0.916** |
| Turn in place, vy (0) | -0.010 / -0.114 | 0.001 / -0.115 | -0.001 / -0.110 |

- himloco follows straights and arcs as well or better, and does not turn in place on Isaac or Gazebo.
- r3 turns in place on all three, but drifts sideways at about 0.11 m/s while it does.

## Nav2 missions with r3 (`run_nav.sh`)

`nav_obstacle`, three seeds, `legged_policy:=<r3 directory> spin_in_place:=true`.

| Seed | MuJoCo | Isaac | Gazebo |
|---|---|---|---|
| 1 | pass | **fail** | pass |
| 2 | pass | **fail** | pass |
| 3 | pass | pass | pass |

Both Isaac failures begin at the start pose, 0.5 m from an obstacle. The robot drifts sideways while turning towards
the path, the controller sees a collision ahead and runs out of patience, and the goal aborts.

- **Seed 1:** the first goal ended before the cancel point, so the cancel step failed. The resumed goal and the second
  goal were both reached (0.025 m and 0.040 m off by truth).
- **Seed 2:** the first goal and its resumption both aborted, 4.37 m short. The second goal was reached.

## Decision

himloco stays the default. It is the better tracker, its forward-arc profile already avoids turning in place, and it
passed this mission on Isaac at the source mass (one run, the
[Isaac source-mass round](../p9-isaac-source-mass-2026-12-23/README.md)). To drive the Go2 with turns in place:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py simulator:=mujoco robot_model:=unitree_go2 \
    map_name:=nav_obstacle mode:=nav spin_in_place:=true \
    legged_policy:=$PWD/docs/status/evidence/training-2026-10-19/go2_walk_r3/policy
```

Not tested: r3 with the forward-arc profile, and r3 on stairs or rough ground. A retraining that penalises sideways
drift during a turn would address the Isaac failures.
