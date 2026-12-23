# P9: PyBullet robots at the mass their description authors (December 23, 2026)

**Status: implemented; before and after measured, missions repeated.** Bullet gives every URDF
link without `<inertial>` 1 kg. Of 97 PyBullet profiles that load, 70 were
too heavy that way. The spawner now loads every one at its source mass.
Nothing got worse; the Kinova arm screen and the ROS 2 hexapod's saved-map
route, which used to fail, pass.

## What changed

`pybullet_spawner` applies `urdf_inertia.bullet_source_mass` by default:

- a fixed link without an inertial gets an explicit zero mass, as URDF means it;
- an empty floating root (`base_footprint`) gets 1e-6 kg, so it stays dynamic;
- a movable link without an inertial cannot be simulated at zero mass. It
  keeps Bullet's 1 kg and the launch log names it. No installed profile has one.

The drive key `pybullet_explicit_massless_frames` keeps its strict form
(`true`) and gains `false`, Bullet's own behaviour, for comparisons.

## Scan

[`scripts/pybullet_mass_scan.py`](../../../../scripts/pybullet_mass_scan.py)
loads each profile both ways and lets it settle for one second
([scan.json](scan.json)). 99 profiles: 97 load, 2 fail with either handling
(`asset_r2_description_r2c6` and its valve variant). With the default, every
loaded profile matches its source mass within 1e-6 kg. Eleven of the 70
heavy ones already declared the fix, so 59 change.

| Robot | Source, kg | Bullet's handling, kg |
|---|---|---|
| oomwoo | 3.58 | 12.58 |
| TurtleBot 4 Lite | 3.38 | 11.38 |
| TurtleBot 4 Standard | 5.39 | 13.39 |
| Unitree Go1 | 13.10 | 21.10 |
| Unitree Go2W | 19.52 | 27.52 |
| Kinova Jaco 2 | 4.84 | 8.84 |
| Bumperbot | 1.07 | 2.07 |

An earlier count (40 of 135) covered installed assets only, not the
repository's own xacro robots.

## Before and after

Same build; "before" restores Bullet's masses through
[bullet_mass](bullet_mass/sitecustomize.py). Three runs each in the rows
below, one run each for everything else ([results](results)).

| Check | Before | After |
|---|---|---|
| Kinova arm screen | 0/3, joint 4 off by 0.085 rad | **3/3**, joint 4 within 0.028 |
| `hexapod_ros2` saved-map route | 1/3, two timeouts | **3/3** |
| oomwoo arcs, asked ±0.5 rad/s | +0.35 to 0.38, −0.24 to −0.30 | ±0.494 to 0.497 |
| oomwoo reverse arc yaw, asked 0.3 rad/s | 0.114–0.124 | 0.300 |
| oomwoo yaw left after Stop | 0.30–0.43 rad/s | at most 0.005 |
| TurtleBot 4 Lite arcs, asked 0.5 | 0.459–0.468 | 0.503 |
| TurtleBot 4 Lite yaw left after Stop | 0.10–0.18 rad/s | at most 0.003 |
| TurtleBot 4 Standard arcs, asked 0.5 | 0.486 | 0.51 |
| Bumperbot reverse arc yaw, asked 0.3 | 0.206–0.211 (one earlier run 0.298) | 0.298 |
| Bumperbot yaw left after Stop | 0.105–0.148 rad/s | at most 0.001 |

Essentially unchanged: LabBot, the four cars, the mecanum car, both tracked
robots, the UR5, UR10, YuMi and Panda screens, the Panda pick and place
(26 s), and the octopod and centipede routes. Both TurtleBots stay limited to
about 0.31 m/s.

**The Kinova's joint 4.** The
[November 18 receipt](../r36-kinova-2026-11-18/README.md) left its overshoot
unexplained and suspected the end effector's default mass. That was right:
the inertia-less end-effector link got 1 kg and a unit-size inertia at the
tip of a 4.84 kg arm. (The other three such links are in the fixed base.)

## Missions

One run each at the source mass ([results/missions](results/missions)). All
seven pass the limits used in the earlier rounds.

| oomwoo job | Nov 28: coverage, time | Now: coverage, time | Distance to dock now |
|---|---|---|---|
| `rooms_office` | 89.5 %, 805 s | 95.8 %, 391 s | 0.052 m, 4.5° |
| `spot` | 96.6 %, 532 s | 90.6 %, 221 s | 0.044 m, 4.1° |
| `zone_keepout` | 97.9 %, 865 s | 99.6 %, 451 s | 0.047 m, 3.5° |

The jobs take about half the time. Other vacuum changes were made between
the two dates, so not all of that is the mass. `spot` covered less than
before, still above the 85 % limit.

Bumperbot and LabBot pass the Nav2 mission (cancel, resume, goal near an
obstacle) on `nav_obstacle` and `nav_maze`. The worst goal error by truth is
0.119 m and 2.9°.

## Limits

- `asset_fetch` is display-only and did not move in either round. The tracked
  robots did not move in round 1 because they take manual commands on
  `/key_vel`; repeats 2 and 3 use it.
- Legged policies have no PyBullet actuation, so the legged robots are only
  known to load at the right mass.
- PyBullet results measured before December 23 on the 59 changed profiles
  were taken at the heavier mass. They stay as recorded.

## Reproduce

[run_round.sh](run_round.sh), [run_repeats.sh](run_repeats.sh) and
[run_missions.sh](run_missions.sh); tabulate with
[compare.py](compare.py)` RUN_DIR`. Each takes the physics lock per cell.
