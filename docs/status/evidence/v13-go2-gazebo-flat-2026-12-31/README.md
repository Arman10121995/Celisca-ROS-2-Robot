# Go2 on the flat obstacle map on Gazebo

**Date:** December 31, 2026. **Cell:** Go2, `nav_obstacle`, Gazebo, 0/1 on
December 30.

## Cause

The mission's second goal, (2.78, −3.22), lies 0.30 m from an obstacle. After a
turn on the spot AMCL's pose was 0.08 m off in x and 0.23 m in y. The lidar then
drew the obstacle 0.07 m from the goal, the planner twice reported "no valid path
found" and the mission aborted 1.84 m before the goal. The robot's centre
was never closer than 0.55 m to an obstacle in the two-second samples.
[amcl_error.py](amcl_error.py) lists the pose error along a recorded mission.

This is the fault the B2 had on this map. Its settings (180 instead of 60 lidar
beams, `alpha4` 0.002 instead of 0.05) were chosen from B2 missions only.
[amcl_replay.py](amcl_replay.py) replays the recorded odometry of two Go2 missions
per simulator through a copy of AMCL, four times each, with lidar scans computed
from the map:

| Simulator | Settings | Mean error at the end | 95 % of errors below | Largest error |
|---|---|---:|---:|---:|
| Gazebo | default | 0.154 m | 0.168 m | 0.27 m |
| Gazebo | B2's | 0.040 m | 0.088 m | 0.11 m |
| MuJoCo | default | 0.053 m | 0.174 m | 0.28 m |
| MuJoCo | B2's | 0.053 m | 0.125 m | 0.17 m |

The 95 % column is the mean over the eight replays.

## Round

[run_all.sh](run_all.sh) drives Gazebo seeds 1 to 6 and MuJoCo seeds 1 to 3
before and after installing [nav_obstacle.yaml](nav_obstacle.yaml) for the Go2.
Rules, fixed before the round:

1. A mission passes if the mission script passes it, both goals are reached
   within 0.25 m of truth and the cancelled drive stops in less than 1.0 s.
2. The settings stay only if more Gazebo missions pass than before and no fewer
   MuJoCo missions do.
3. All runs count.

**Results:** pending.
