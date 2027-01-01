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

## Results

January 1, 2027. Gazebo went from **2 to 3 of 6** missions and MuJoCo stayed at
3 of 3, so by rule 2 the settings stay. The Go2 now loads them on this map from
`src/robot_lab_localization/config/robots/unitree_go2/nav_obstacle.yaml`.

Each cell gives the true error at goal A / goal B in metres.

| Simulator, seed | Before | Passed | After | Passed |
|---|---|---|---|---|
| Gazebo 1 | 0.216 / 0.197 | yes | 0.194 / 0.216 | no, no stop test |
| Gazebo 2 | 0.100 / 0.357, B aborted | no | 0.204 / 0.212 | no, no stop test |
| Gazebo 3 | 0.204 / 0.181 | yes | 0.075 / 0.247 | yes |
| Gazebo 4 | 0.104 / 2.372, B aborted | no, no stop test | 0.190 / 0.271 | no |
| Gazebo 5 | 0.124 / 0.192 | no, no stop test | 0.198 / 0.192 | yes |
| Gazebo 6 | 0.271 / 0.086 | no | 0.104 / 0.191 | yes |
| MuJoCo 1 | 0.168 / 0.112 | yes | 0.135 / 0.142 | yes |
| MuJoCo 2 | 0.159 / 0.185 | yes | 0.143 / 0.187 | yes |
| MuJoCo 3 | 0.164 / 0.179 | yes | 0.157 / 0.196 | yes |

The gain is one mission in six, which chance alone could give. Two things changed:

- No goal was aborted after the change; two were before. One of those two (seed 4)
  failed with "no valid path found", the fault described above.
- All twelve Gazebo goals were reached, the worst 0.271 m away.

The pose error at the end of the missions did not clearly shrink on Gazebo
(0.07–0.15 m before, 0.03–0.21 m after), unlike in the replay. The goals
differ between the two halves, because a seed does not fix them.

**What still fails.** "No stop test" means that the first drive ended before the
robot had gone the 1 m after which the test cancels it. All four cases, two in each
half, look the same: within about a second of starting, the path follower reports
"collision ahead" and stops, the recovery turn and the back-up do not clear it, and
the first goal is given up after 0.9 m. The repeated goal then succeeds. This does
not depend on the localization settings. The cause was found later: the robot walks
an arc into the block beside its start instead of turning first
([analysis](../v13-go2-turn-first-2027-01-01/README.md)).

**Limit.** The installed MuJoCo simulator already had the
[foot-contact change](../r12-mujoco-foot-creep-2026-12-31/README.md) in both halves.

Reports: [before](before/), [after](../v13-failing-cells-2026-12-26/go2_amcl_nav/),
[run times](progress.txt).
