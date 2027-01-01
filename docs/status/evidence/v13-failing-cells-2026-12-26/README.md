# V13: repeating support-matrix cells that failed or were thin, December 26

This round repeats cells of the
[support matrix](../support-matrix-2026-12-26/README.md) and fixes the camera
calibration. The pass limits are the matrix's own and were not changed. Every
measured run is listed here, including the failures.

| Group | Result |
|---|---|
| Drive and command-loss screens | 22/22 |
| A1, `nav_obstacle`, Isaac | 3/3 |
| B2, `nav_obstacle`, Isaac | 2/3 |
| B2, `nav_obstacle`, MuJoCo | 1/3 in the first round, 6/6 in the repeat |
| B2 on the corrected map, December 27 | MuJoCo 5/6, Isaac 2/3 |
| B2 on Isaac, planning forward curves, December 31 | 6/6 |
| Stretch 3, `nav_obstacle`, Isaac | 4/4 in the stopped round, 6/6 with working limits |
| Stretch 3, `nav_obstacle`, PyBullet | 2/4 in the stopped round, 3/6 with working limits, 6/6 with corrected odometry |
| TurtleBot 4 standard and lite, `nav_obstacle`, PyBullet, corrected odometry | 2/2 |
| TurtleBot 3 and 4, `molar_hri` and `probot_l`, `nav_obstacle`, four simulators | 27/28 |
| The same seven robots on the corrected map | 28/33 |
| TurtleBot 3 and 4 with the wider margin, corrected map, December 27 | 25/25 |
| Husky, `nav_obstacle`, four simulators | 5/10, then 10/12 with the skid-steer motion model, then 9/15 on the corrected map (Gazebo 0/6), then 6/6 on Gazebo with a wheel slip |
| TIAGo, `nav_obstacle`, MuJoCo, PyBullet and Isaac | 1/9, then 3/9 with its arm tucked |
| TIAGo, `nav_obstacle`, MuJoCo with the corrected wheel gain, December 27 | 3/3 |
| Stretch 3 fetch in a walled room, PyBullet and Isaac | 3/3 |
| Bumperbot, open office, second round, December 27 | Gazebo 5/6, MuJoCo 3/3, PyBullet 1/1, Isaac 0/1 |
| Bumperbot camera calibration, final code | 4/4 simulators |

## Camera calibration

Bumperbot turns twice on the spot among 14 chessboards, stops for each view,
and fits a pinhole camera. A run passes with a reprojection error (RMS) below
1 px, a focal length within 3 % and a centre within 1.5 px of the published
camera info. One run per simulator and round.

| Round | Code | Gazebo | MuJoCo | PyBullet | Isaac |
|---|---|---|---|---|---|
| 1 | `84fc1967` | pass | pass | fail, 2 of 182 views | fail, RMS 1.757 |
| 2 | same | not run | not run | fail, 1–2 views | fail, RMS 1.316 |
| 3 | `b7e9c321` | pass, 0.573 | pass, 0.597 | pass, 0.798 | fail, 1.287 |
| 4 | `bc7eb612` | pass, 0.230 | pass, 0.109 | pass, 0.297 | pass, 0.269 |
| 5 | `f8f3ce10` | pass, 0.258 | pass, 0.125 | pass, 0.284 | pass, 0.261 |

**PyBullet:** the camera drew each textured board twice in the same plane,
once with its picture and once as a plain collision shape. The boards came out
speckled and were not detected. Textured models are now drawn once.

**Isaac:** some views show a board partly hidden. OpenCV still returned all
its corners, with one of them 7 to 19 px off. About ten such views raised the
error. A view now counts only if all its corners lie on one flat grid, within
0.3 of a square.

I first blamed Isaac's image noise. Averaging eight still frames halved the
noise (27 to 13.6 grey levels), but the error barely moved (1.316 to 1.287),
so noise was not the main cause. The averaging stays in the check.

Recalibrating the saved frames shows the effect of the corner check alone
([replay_calibration.py](replay_calibration.py)):

| Frames | RMS without the check (px) | RMS with it (px) |
|---|---|---|
| Round 2, Isaac, single frames | 1.316 | 0.714 |
| Round 3, Isaac | 1.287 | 0.254 |
| Round 3, Gazebo | 0.573 | 0.249 |
| Round 3, MuJoCo | 0.597 | 0.115 |
| Round 3, PyBullet | 0.798 | 0.286 |

These figures reuse the same frames; rounds 4 and 5 are the independent test.

### The live `camera_calibration` node

The pass rule judges the fit made by the check script. The node that a launch
starts was much worse, and these rounds did not judge it. In round 4 it gave
no result on three of the four simulators:

| Simulator | Views kept | Focal length (px) | Centre (px) |
|---|---|---|---|
| Camera info (MuJoCo, Isaac) | | 221.77 | 159.5, 119.5 |
| Gazebo | 12 of 15 needed | no result | |
| MuJoCo | 12 | no result | |
| PyBullet | 14 | no result | |
| Isaac | 15 | 223.26 | 166.95 across |

It needed views to differ twice as much as the script did, stopped at its
first fit, and fitted lens distortion that these cameras do not have. The node
now uses the script's 0.05 limit, fits again every five views up to 40, and
leaves out distortion when the camera info has none (`model: auto`).

Round 5 ran the changed node. It gave a result on all four simulators, and
each last result meets the limits used for the script:

| Simulator | Views | RMS (px) | Focal length (px) | Centre (px) | Camera info centre (px) |
|---|---|---|---|---|---|
| Gazebo | 35 | 0.261 | 220.85 | 158.73, 119.10 | 160, 120 |
| MuJoCo | 30 | 0.112 | 221.64 | 159.40, 119.41 | 159.5, 119.5 |
| PyBullet | 40 | 0.303 | 221.37 | 159.99, 119.04 | 160, 119 |
| Isaac | 40 | 0.683 | 220.76 | 158.63, 120.03 | 159.5, 119.5 |

- **Early results can be poor.** On Isaac the first fit, from 15 views, was
  5.7 % short in focal length and 5.4 px off centre. It met the limits only
  from the 35th view, so use the last result, not the first.
- **Averaging.** The node fits single frames. The script averages eight still
  frames, which may be why its Isaac error is lower (0.261 px).
- **Pass rule.** The matrix still judges the script's fit only.

## Legged missions on `nav_obstacle`

Each mission cancels a goal, resumes it, then drives to a goal beside an
obstacle. Goals must be within 0.25 m by simulator truth.

| Robot | Simulator | Seed | Resumed goal error (m) | Goal by the obstacle (m) | Result |
|---|---|---|---|---|---|
| A1 | Isaac | 1 | 0.095 | 0.059 | pass |
| A1 | Isaac | 2 | 0.159 | 0.105 | pass |
| A1 | Isaac | 3 | 0.092 | 0.111 | pass |
| B2 | Isaac | 1 | 0.151 | 0.346 | fail |
| B2 | Isaac | 2 | 0.043 | 0.060 | pass |
| B2 | Isaac | 3 | 0.108 | 0.158 | pass |
| B2 | MuJoCo | 1 | 0.189 | 0.100 | pass |
| B2 | MuJoCo | 2 | 0.270 | 0.074 | fail |
| B2 | MuJoCo | 3 | 0.069 | 0.992, aborted | fail |

- **B2, Isaac, seed 1:** localization put the robot 0.188 m from the goal, so
  Nav2 reported success. The true error was 0.346 m.
- **B2, MuJoCo, seed 2:** the mission script passes this run, because it
  accepts 0.30 m for legged robots. The matrix does not.

**The three B2 MuJoCo runs were not on a quiet host.** I had started a frame
replay beside them (03:49 to 03:52, single-threaded and at low priority) and
stopped it when I noticed. The runs were therefore repeated alone, with seeds
1 to 6 fixed in advance and all of them counted: **6/6 pass**.

| Seed | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Resumed goal error (m) | 0.201 | 0.121 | 0.056 | 0.093 | 0.022 | 0.104 |
| Goal by the obstacle (m) | 0.210 | 0.097 | 0.170 | 0.031 | 0.070 | 0.246 |

Seed 6 is only 4 mm inside the limit, so the B2 can still miss it. The
repeat does not prove that the replay caused the earlier failures: both
rounds are small and vary from run to run. The matrix shows the repeat,
because it is the newest round; the first round stays indexed.

## Stretch 3 on `nav_obstacle`

Stretch 3 got its own Nav2 settings on December 26: its real radius, goal
tolerance and speeds. Six seeds per simulator were fixed in advance.

**Stopped round** ([stretch_nav/](stretch_nav/)): the DWB controller still
used the generic speeds, because launch parameters override the robot's file.
I stopped the round after eight runs. PyBullet seed 5 was cut off part-way and
is not a result.

**Repeat with working limits** ([stretch_limits_nav/](stretch_limits_nav/)):

| Simulator | Seed | Resumed goal error (m) | Goal by the obstacle (m) | Heading there (°) | Result |
|---|---|---|---|---|---|
| Isaac | 1 | 0.092 | 0.042 | 2 | pass |
| Isaac | 2 | 0.020 | 0.146 | 3 | pass |
| Isaac | 3 | 0.065 | 0.115 | -3 | pass |
| Isaac | 4 | 0.067 | 0.098 | 3 | pass |
| Isaac | 5 | 0.031 | 0.080 | 2 | pass |
| Isaac | 6 | 0.101 | 0.041 | 4 | pass |
| PyBullet | 1 | 0.104 | 0.089 | 1 | pass |
| PyBullet | 2 | 0.039 | 0.380, aborted | 89 | fail |
| PyBullet | 3 | 0.062 | 0.080 | -1 | pass |
| PyBullet | 4 | 0.052 | 0.114, aborted | 73 | fail |
| PyBullet | 5 | 0.049 | 0.412, aborted | 91 | fail |
| PyBullet | 6 | 0.101 | 0.050 | -3 | pass |

In the stopped round, all four Isaac runs passed. On PyBullet, seeds 1 and 2
passed, seed 3 ended 4.0 m from the resumed goal, and seed 4 aborted.

**PyBullet's odometry had a fault.** It published the velocity of the
robot's centre of mass as the velocity of `base_link`. Stretch 3's centre of
mass lies beside `base_link`, so each turn on the spot added a false sideways
speed of about 0.087 m/s per rad/s, and the localization filter used it. The
published velocity is now that of `base_link` (`eecbb297`).

**Repeat with corrected odometry** ([odometry_nav/](odometry_nav/), revision
`97865654`): the same six seeds, plus one seed for each TurtleBot 4, whose
centre of mass is also off `base_link`. **8/8 pass.**

| Robot | Seed | Resumed goal error (m) | Goal by the obstacle (m) | Heading there (°) | Before the fix |
|---|---|---|---|---|---|
| Stretch 3 | 1 | 0.109 | 0.047 | 2 | pass |
| Stretch 3 | 2 | 0.054 | 0.130 | 3 | fail |
| Stretch 3 | 3 | 0.051 | 0.034 | -3 | pass |
| Stretch 3 | 4 | 0.024 | 0.108 | -2 | fail |
| Stretch 3 | 5 | 0.082 | 0.074 | 2 | fail |
| Stretch 3 | 6 | 0.098 | 0.032 | 3 | pass |
| TurtleBot 4 standard | 1 | 0.011 | 0.055 | 0 | not run |
| TurtleBot 4 lite | 1 | 0.053 | 0.085 | 0 | not run |

On seed 4, a left turn at 0.36 rad/s used to report 0.031 m/s sideways. It now
reports 0.0001 m/s, which matches the simulator's truth.

## Nine wheeled robots with their own speed limits

[limits_nav/](limits_nav/) (revision `57fe14c4`) repeats `nav_obstacle` for
the robots whose own Nav2 speed limits had not reached the controller before.
Each robot ran seed 1 on every simulator it supports. A cell whose first run
failed got seeds 2 and 3, and all runs count. **33 of 47 pass.**

Each cell shows the error of the resumed goal and of the goal by the obstacle,
in metres.

| Robot | Gazebo | MuJoCo | PyBullet | Isaac |
|---|---|---|---|---|
| TurtleBot3 Burger | 0.171, 0.047 | 0.130, 0.028 | 0.088, 0.040 | 0.071, 0.098 |
| TurtleBot3 Waffle | **0.257**, 0.075 | 0.040, 0.081 | 0.088, 0.052 | 0.012, 0.041 |
| TurtleBot3 Waffle Pi | 0.071, 0.065 | 0.047, 0.064 | 0.021, 0.062 | 0.087, 0.072 |
| TurtleBot 4 standard | 0.030, 0.076 | 0.091, 0.027 | 0.012, 0.078 | 0.082, 0.091 |
| TurtleBot 4 lite | 0.022, 0.088 | 0.095, 0.029 | 0.060, 0.062 | 0.085, 0.018 |
| `molar_hri` | 0.160, 0.193 | 0.057, 0.048 | 0.045, 0.062 | 0.069, 0.041 |
| `probot_l` | 0.171, 0.204 | 0.071, 0.062 | 0.059, 0.108 | 0.094, 0.021 |

The Waffle on Gazebo missed the 0.25 m limit by 7 mm. The mission script
accepts 0.30 m and passed it, so it got no further seeds in this round.

| Robot | Simulator | Seed 1 | Seed 2 | Seed 3 | Passed |
|---|---|---|---|---|---|
| Husky | Gazebo | 0.512, 0.144 | 0.350, 0.151 | 0.422, 0.144 | 0/3 |
| Husky | MuJoCo | 0.111, 0.073 | | | 1/1 |
| Husky | PyBullet | aborted, 3.953 | 0.161, 0.154 | 0.131, 0.139 | 2/3 |
| Husky | Isaac | aborted, 3.819 | 0.097, 0.113 | 0.021, 0.110 | 2/3 |
| TIAGo | MuJoCo | aborted, 4.229 | aborted, 5.423 | aborted, 4.541 | 0/3 |
| TIAGo | PyBullet | aborted, 3.332 | aborted, 4.422 | 0.084, 0.101 | 1/3 |
| TIAGo | Isaac | aborted, 4.119 | aborted, 4.257 | aborted at 0.057 | 0/3 |

- **Husky:** a skid-steer robot slips sideways when it turns. The
  localization filter used the motion model for two-wheeled robots, which
  reads that slip as extra turning and spreads its estimate. Skid-steer robots
  now use the model that allows sideways motion.
- **TIAGo on PyBullet and Isaac:** it started with its arm stretched out,
  although its clearance was computed with the arm tucked. It now starts
  tucked. Nav2's recovery turns also exceeded its turn rate, and no longer do.
- **TIAGo on MuJoCo:** its laser scans arrived late. The spawner now sends
  them on time.

These changes are in revision `02f556cb`.

### Repeat of Husky and TIAGo

[skid_tiago_nav/](skid_tiago_nav/) (revision `18a96174`,
[run_skid_tiago.sh](run_skid_tiago.sh)) repeats both with seeds 1 to 3, fixed in
advance. It also uses the corrected map described below, so it tests the robot
fixes and the map together. **13 of 21 pass.** Errors in metres, in the same
order as above:

| Robot | Simulator | Seed 1 | Seed 2 | Seed 3 | Passed |
|---|---|---|---|---|---|
| Husky | Gazebo | 0.226, **0.345** | 0.152, 0.146 | 0.163, 0.140 | 2/3 |
| Husky | MuJoCo | 0.026, 0.063 | 0.093, 0.129 | 0.090, 0.121, first goal aborted | 2/3 |
| Husky | PyBullet | 0.160, 0.040 | 0.171, 0.132 | 0.161, 0.086 | 3/3 |
| Husky | Isaac | 0.089, 0.114 | 0.199, 0.172 | 0.194, 0.033 | 3/3 |
| TIAGo | MuJoCo | aborted at 0.019 | aborted at 0.064 | aborted at 0.138 | 0/3 |
| TIAGo | PyBullet | 0.119, 0.083 | 0.102, 0.065 | 0.049, 0.167 | 3/3 |
| TIAGo | Isaac | aborted at 0.091 | aborted at 0.116 | aborted at 0.101 | 0/3 |

- **Husky, Gazebo, seed 1:** the base slid while it turned to its final
  heading. Localization said 0.227 m, the truth was 0.345 m.
- **Husky, MuJoCo, seed 3:** the controller refused the path near an obstacle
  and gave the first goal up. This is the margin problem described
  [below](#paths-too-close-to-obstacles).
- **TIAGo, MuJoCo and Isaac:** it reached both goals but could not finish the
  turn to the final heading. It turned much more slowly than commanded:

| Commanded turn (rad/s) | True turn on Isaac | True turn on MuJoCo after the fix below |
|---|---|---|
| 0.05 | 0.001 | 0.034 |
| 0.1 | 0.02 | 0.076 |
| 0.2 | 0.11 | 0.171 |
| 0.4 | 0.29 | 0.215 |

On MuJoCo the wheel servo was too weak for the wheels' own friction. Its gain
is now 100 instead of 10. On Isaac the swaying arm probably keeps stopping the
base ([cause, fix and queued round](../r36-isaac-drive-hold-2026-12-26/README.md)).

### TIAGo on MuJoCo with the corrected wheel gain, December 27

[tiago_gain_nav/](tiago_gain_nav/) (revision `2eb91252`,
[run_tiago_turns.sh](run_tiago_turns.sh)) repeats the MuJoCo missions with
seeds 1 to 3, fixed in advance. **3 of 3 pass.** The largest heading error is
3.2° and every stop took at most 0.52 s.

| Seed | First goal (m) | Goal near an obstacle (m) |
|---|---|---|
| 1 | 0.072 | 0.114 |
| 2 | 0.085 | 0.158 |
| 3 | 0.082 | 0.132 |

The same script should also have tried six changes to the Isaac model, one at a
time. That part gave no answer ([log](tiago_isaac/turns-aborted.txt)). Six of
its seven settings, including the unchanged model, stopped at start-up because
of an error in my friction correction for
[EVE](../r36-eve-2026-12-26/README.md). The seventh, without the source
friction values, ran, but the base did not move at all. The error is fixed, and
[run_tiago_isaac_turns.sh](run_tiago_isaac_turns.sh) repeated this part.

### TIAGo on Isaac: six changes to the model, December 27

Revision `b6d5c871`, one run per setting ([log](tiago_isaac/turns.txt)). The
table shows the true speed of the base for each command.

| Setting | Turn 0.05 | Turn 0.10 | Turn 0.20 | Turn 0.40 rad/s | Drive 0.10 m/s |
|---|---:|---:|---:|---:|---:|
| Unchanged | 0.004 | 0.030 | 0.107 | 0.281 | 0.085 |
| No losses in the wheel joints | 0.020 | 0.057 | 0.146 | 0.341 | 0.096 |
| Wheel motor limit 60 | 0.004 | 0.030 | 0.105 | 0.290 | 0.086 |
| Narrow tyres | 0.008 | 0.044 | 0.138 | 0.324 | 0.086 |
| 64 position, 16 velocity iterations | 0.018 | 0.056 | 0.140 | 0.299 | 0.091 |
| **Physics at 240 Hz** | 0.032 | 0.071 | 0.151 | 0.345 | 0.095 |
| Without the source friction values | 0 | 0 | 0 | 0 | 0 |

- More motor torque changes nothing, so the motors are not too weak.
- 240 Hz helps most, but the base still reaches only 64 to 86 % of the turn
  command. No single setting is a full correction.
- The model is unchanged. No setting was adopted.

TIAGo passes its missions on Isaac all the same since it follows the path with
Regulated Pure Pursuit instead of DWB: 3 of 3 on `nav_obstacle`
([round](../r59-rooms-rpp-2026-12-27/README.md)). Slow turning remains a limit.

## The map was drawn too large

In the 28 runs of the first table, the estimated position was off to the same
side: on average 0.022 m towards -x and 0.061 m towards -y. While
looking for the cause I found that the arena generators drew each side of an obstacle one or two cells
(0.05 m each) too far out:

| Side of an obstacle | Drawn outside the real face by |
|---|---|
| Low x | 0.05 m |
| High x | 0.10 m |
| Low y | 0.10 m |
| High y | 0.05 m |

A cell is now occupied only when its centre lies inside the obstacle, so a face
is at most half a cell (0.025 m) off. Fifteen generated maps were redrawn, and
`src/robot_lab_maps/test/test_box_occupancy.py` compares every one with its
world. All rounds up to `odometry_nav` used the old maps.

### Round on the corrected map

[map_nav/](map_nav/) (revision `18a96174`, [run_map.sh](run_map.sh)) repeats
the seven robots of the first table with seed 1 on four simulators, and the
Waffle on Gazebo with seeds 1 to 6. The seeds were fixed in advance and all runs
count. **28 of 33 pass**, against 27 of 28 on the old map.

| Robot | Gazebo | MuJoCo | PyBullet | Isaac |
|---|---|---|---|---|
| TurtleBot3 Burger | 0.182, 0.227 | 0.102, 0.067 | 0.128, 0.051 | 0.087, 0.064 |
| TurtleBot3 Waffle | see below | 0.100, 0.102 | 0.065, 0.097 | 0.091, **aborted at 2.069** |
| TurtleBot3 Waffle Pi | 0.101, 0.116 | 0.125, 0.100 | 0.079, 0.102 | 0.112, 0.146 |
| TurtleBot 4 standard | 0.083, 0.091 | 0.077, 0.081 | 0.053, 0.091 | 0.077, 0.060 |
| TurtleBot 4 lite | **aborted at 3.327**, 0.102 | 0.052, 0.085 | 0.106, 0.094 | 0.073, 0.055 |
| `molar_hri` | 0.221, 0.217 | 0.094, 0.059 | 0.086, 0.069 | 0.077, 0.015 |
| `probot_l` | 0.190, 0.175 | 0.130, 0.050 | 0.063, 0.101 | 0.097, 0.034 |

| Waffle on Gazebo, seed | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Resumed goal error (m) | 0.242 | aborted, 3.304 | aborted, 3.292 | 0.168 | aborted, 3.109 | 0.158 |
| Goal by the obstacle (m) | 0.125 | aborted, 3.132 | 0.052 | 0.079 | aborted, 7.381 | 0.170 |

### The B2 on the corrected map

[map_b2_nav/](map_b2_nav/) (December 27, revision `d0f1c8f4`) ran MuJoCo with
seeds 1 to 6 and Isaac with seeds 1 to 3, all fixed in advance.
**MuJoCo passes 5 of 6 and Isaac 2 of 3.**

| Seed | MuJoCo, resumed goal error (m) | MuJoCo, goal by the obstacle (m) | Isaac, resumed goal error (m) | Isaac, goal by the obstacle (m) |
|---|---|---|---|---|
| 1 | 0.081 | 0.220 | 0.006 | 0.177 |
| 2 | 0.050 | 0.157 | 0.009 | **0.471** |
| 3 | 0.065 | 0.191 | 0.072 | 0.197 |
| 4 | 0.023 | 0.066 | | |
| 5 | 0.185 | 0.202 | | |
| 6 | 0.152 | **0.275** | | |

The mission script passes MuJoCo seed 6, because it accepts 0.30 m for legged
robots. The matrix does not.

The recordings show two separate faults:

- **Isaac, seed 2: localization jumped while the robot turned.** Within 1.5 s
  of a recovery turn on the spot, the position estimate moved from 0.11 m to
  0.53 m off, and it stayed wrong. The leg odometry was within about 2 cm all
  the time. AMCL's `alpha4` setting scatters the position guesses in proportion
  to the turn, which suits a wheeled base that slips, and AMCL uses only 60 of
  the 360 lidar beams. I replayed the recordings through a copy of the AMCL
  algorithm, with four random seeds per recording:

  | Settings | Isaac, replays more than 0.30 m off | MuJoCo, same |
  |---|---|---|
  | Current | 7 of 12 | 0 of 24 |
  | `alpha4` 0.01 instead of 0.05 | 1 of 12 | 0 of 24 |
  | 180 beams, `alpha4` 0.002 | 0 of 12, at most 0.17 m | 0 of 24 |

  The last row is now the B2's setting for this map
  (`src/robot_lab_localization/config/robots/unitree_b2/nav_obstacle.yaml`).
- **MuJoCo: the leg odometry jumps.** In single steps of 0.04 s it moved 0.05
  to 0.11 m, which would be 2 to 4 m/s for a robot walking at 0.5 m/s. When a
  foot lands, the joint speeds of all legs are briefly wrong. The odometry then
  followed the least wrong foot and stayed with it for 3 to 5 samples.
  Part of the error was avoidable: the simulator sends the joints before the
  attitude sensor, so the odometry combined joint speeds with an attitude that
  was 0.02 s old. It now pairs readings of the same instant. When no foot fits,
  it keeps the last velocity for at most 0.05 s.

I replayed 40 recordings through the old and the new odometry. The main columns:

| Recordings | 99 % of steps below (m) | Error over 1 s, 99 % below (m) | Drift (%) |
|---|---|---|---|
| MuJoCo B2, 10 | 0.020 → 0.007 | 0.229 → 0.162 | 6.4 → 5.3 |
| MuJoCo A1, 5 | 0.010 → 0.004 | 0.114 → 0.098 | 5.2 → 5.2 |
| MuJoCo Go2, 5 | 0.004 → 0.003 | 0.076 → 0.066 | 2.4 → 2.5 |
| MuJoCo G1, 4 | 0.012 → 0.003 | 0.097 → 0.050 | 1.2 → 1.5 |
| Isaac B2, 5 | 0.001 → 0.001 | 0.042 → 0.012 | 0.5 → 0.5 |
| Isaac G1, 3 | not compared | **0.266 → 0.320** | **11.5 → 12.1** |

Go2 on Isaac and on Gazebo changed little. The worst single jump of the B2
stayed at 0.114 m, and G1 on Isaac got slightly worse. Longer holds of 0.10 and
0.20 s made A1 and G1 worse. `scripts/leg_odometry_replay.py` repeats this.

**Repeat: 8 of 12 passed.** `run_b2_repeat.sh` drove the B2 with the new room
settings and the new odometry, seeds 1 to 6 on MuJoCo and on Isaac
([reports](b2_amcl_odometry/)). These marks were set before the run: a mission
passes when both goals end within 0.25 m of truth, and all 12 runs count. The
table gives the true error at the first and second goal in metres.

| Seed | MuJoCo | Isaac |
|---|---|---|
| 1 | 0.118 / 0.212 | 0.033 / 0.112 |
| 2 | 0.071 / **0.264** | 0.100 / **0.569** |
| 3 | 0.056 / 0.145 | 0.060 / 0.171 |
| 4 | 0.052 / **0.327** | 0.093 / 0.184 |
| 5 | 0.152 / 0.110 | 0.081 / **0.495** |
| 6 | 0.131 / 0.235 | 0.057 / 0.170 |

The two simulators fail for different reasons.

- **Isaac: the planner ignored the robot's length.** Seeds 2 and 5 were aborted
  about 0.5 m short of a goal 0.35 to 0.40 m from a wall. The B2 is 1.1 m long.
  Its 2D planner treats it as a circle and led it to the goal at an angle where
  its nose would have touched the wall. The path follower refused to go on
  ("collision ahead" 53 and 51 times). On MuJoCo the B2 already plans forward
  curves with its real outline, and that warning came up six times in six runs.
  Since December 31 it does so on Isaac too (`no_spin_in_place` in `robots.yaml`).
- **MuJoCo: two errors add up.** Nav2 stops within 0.15 m of the goal, and the
  position estimate was up to 0.16 m off. About 0.05 m of that in x and in y is
  the [constant AMCL offset](#the-position-offset-stays). Nothing was changed
  here.

**Isaac again, December 31: 6/6.** `run_b2_isaac_curves.sh` repeated seeds 1 to 6
on Isaac with the new planner ([reports](b2_isaac_curves/)). Set before the run:
both goals within 0.25 m of truth, all six runs count, and the change is kept
only if more than four pass. All six passed, so it stays.

| Seed | True error at the two goals (m) | Time to stop (s) |
|---|---|---|
| 1 | 0.108 / 0.159 | 0.38 |
| 2 | 0.036 / 0.163 | 0.79 |
| 3 | 0.113 / 0.234 | 0.31 |
| 4 | 0.202 / 0.173 | 0.32 |
| 5 | 0.085 / 0.116 | 0.34 |
| 6 | 0.077 / 0.181 | 0.33 |

Seeds 2 and 5, which had been aborted about 0.5 m short, now reach both goals.
The largest error, 0.234 m, is close to the limit.

### Paths too close to obstacles

The true-size map exposed a setting that was too small. Nav2 keeps paths away
from walls by an inflation radius. For the TurtleBot3 Waffle this was 0.35 m,
hardly more than the robot itself. The oversized walls had supplied the missing
distance. On the new map the planner cut corners, and the path follower then
refused to drive on ("collision ahead"). It refused 13 to 30 times in five of
the six Waffle runs on Gazebo, and at most once per run on the old map. The
Waffle Pi already had 0.65 m and never refused.

| Robot | Inflation radius before (m) | Now (m) |
|---|---|---|
| TurtleBot3 Waffle | 0.35 | 0.65 |
| TurtleBot3 Burger, TurtleBot 4 standard and lite | 0.35 | 0.55 |
| Husky | 0.85 | 1.05 |

[run_turtlebots.sh](run_turtlebots.sh) repeated these five robots on December 27
with seeds fixed in advance ([reports](turtlebot_nav/)). The number after the
count is the largest goal error by simulator truth; the limit is 0.25 m.

| Robot | Gazebo | MuJoCo | PyBullet | Isaac |
|---|---|---|---|---|
| TurtleBot3 Waffle | 6/6, 0.206 m | 1/1, 0.129 m | 1/1, 0.136 m | 3/3, 0.193 m |
| TurtleBot3 Burger | 1/1, 0.181 m | 1/1, 0.103 m | 1/1, 0.130 m | 1/1, 0.158 m |
| TurtleBot 4 lite | 3/3, 0.131 m | 1/1, 0.127 m | 1/1, 0.103 m | 1/1, 0.119 m |
| TurtleBot 4 standard | 1/1, 0.117 m | 1/1, 0.118 m | 1/1, 0.101 m | 1/1, 0.089 m |
| Husky | **0/6** | 3/3, 0.112 m | 3/3, 0.182 m | 3/3, 0.200 m |

The wider margin solved the TurtleBot aborts: all 25 missions passed. One
Waffle run on Gazebo still refused to drive on six times, recovered once and
passed.

### Husky on Gazebo turns about the wrong point

Husky failed all six Gazebo missions. Errors at the two scored goals were
0.09 to 0.45 m, and 1.74 m in one aborted run; four goals were aborted. The
earlier Gazebo round, on the old map, passed 2 of 3.

[turn_drift.py](turn_drift.py) measures from simulator truth how far the base
moves sideways while Nav2 commands a turn on the spot at 0.15 rad/s. Zero means
that the robot turns about its own centre.

| Simulator | Sideways movement per radian (m) |
|---|---|
| Gazebo, six runs | 0.16 to 0.22, always to the left when turning left |
| MuJoCo, three runs | 0.003 to 0.004 |
| PyBullet, three runs | -0.010 to 0.020 |
| Isaac, three runs | -0.053 to 0.077 |

On Gazebo, Husky therefore turns about a point about 0.2 m behind its centre,
close to the rear axle. Neither the wheel odometry nor the planner knows this:
localization was up to 0.26 m wrong during such turns, and a robot that has
reached its goal leaves it again while turning to the final heading.

A likely cause is how Gazebo's physics engine (DART) treats friction. All four
wheels must slide sideways in a turn. DART limits the friction force on each
axis separately, so sliding wheels push equally hard at both axles and nothing
brings the turning point back to the middle.
[husky_turn_model.py](husky_turn_model.py), a simplified model of the robot with
this friction rule, gives 0.18 m per radian at 0.15 rad/s. With a small sideways
slip in the wheels, a setting that DART supports, the model gives about zero.

[run_husky_slip.sh](run_husky_slip.sh) tries this in Gazebo with six slip
values. Each one uses its own copy of the model, so the installed robot stays as
it is. Fixed beforehand: I take the smallest value for which

- the sideways movement at 0.15 rad/s is at most 0.03 m per radian in both
  directions, and no larger than without slip at 0.5 and 1.0 rad/s;
- the speed straight ahead and in reverse differs by at most 2 % from the run
  without slip.

If no value does this, the setting is not used. If one does, Husky gets it and
drives six new missions with seeds 1 to 6.

**Result (December 28 and 31): 0.001 is the smallest value that meets both.**
Sideways movement in metres per radian, left turn and right turn, by simulator
truth ([reports](husky_slip/)):

| Slip | 0.15 rad/s | 0.5 rad/s | 1.0 rad/s | Rule |
|---|---|---|---|---|
| 0 | 0.250, 0.254 | -0.024, 0.215 | -0.166, -0.090 | |
| 0.0003 | 0.021, 0.014 | -0.026, 0.168 | -0.041, -0.072 | left turn at 0.5 rad/s slightly larger |
| 0.0006 | -0.001, -0.001 | -0.029, 0.110 | -0.028, -0.071 | left turn at 0.5 rad/s slightly larger |
| **0.001** | 0.000, 0.000 | -0.009, 0.021 | -0.049, -0.062 | **met** |
| 0.002 | 0.000, 0.000 | -0.002, 0.000 | -0.030, 0.025 | met |
| 0.02 | -0.002, 0.003 | -0.011, 0.010 | -0.020, 0.023 | met |

In the first round the model without slip had turned itself against an obstacle
and could not drive straight. [run_husky_slip_straight.sh](run_husky_slip_straight.sh)
repeated that part from the start position: with and without slip, Husky drove
0.400 m/s ahead and 0.300 m/s in reverse.

The slip is a launch setting for Gazebo (`gazebo_wheel_slip` in the robot's lab
settings), not a change of the Husky model. The model's checksum is part of its
measured certificates for all four simulators, and the other three do not need
the slip. The change is [husky_slip.patch](husky_slip.patch).
[run_husky_slip_nav.sh](run_husky_slip_nav.sh) applies it and drives the six
missions. A goal passes with a true error of 0.25 m or less, as before, and
every run counts. The setting stays if more of the six pass than the 0 of 6
without it.

**First mission round (December 31): not a test of the slip.** The six missions
ran without it. The launch file added the slip only when a robot is displayed,
not when it navigates. My test had checked that the setting reached the launch
file, not that the spawned model contained it. The runs count as a second round
of the old behaviour ([reports](husky_slip_nav/)): 0 of 6 passed.

| Seed | Goal A, true error (m) | Goal B, true error (m) | Sideways per radian (m) |
|---|---|---|---|
| 1 | 0.300 | 0.034, aborted | 0.199 |
| 2 | 0.355 | 0.172 | 0.221 |
| 3 | 0.389 | 0.187 | 0.220 |
| 4 | 0.276 | 0.121, aborted | 0.199 |
| 5 | 0.032, aborted | 0.261 | 0.211 |
| 6 | 0.413 | 1.642, aborted | 0.104 |

Three goals were aborted within 0.13 m of the target. Those runs have 14 to 16
separate turns on the spot, the others 2 to 6: the robot reaches the goal,
leaves it while turning to the final heading and starts again.

[husky_slip_navigation.patch](husky_slip_navigation.patch) adds the slip in
navigation launches too, with a test of the published model.
[run_husky_slip_nav2.sh](run_husky_slip_nav2.sh) drives the same six seeds with
it and saves the model Gazebo receives. The rule is unchanged.

**Second mission round (January 1): 6 of 6 passed**, so the setting stays. The
model Gazebo received has the slip on all four wheels
([reports](husky_slip_nav2/), [model](husky_slip_nav2/spawned.txt)).

| Seed | Goal A, true error (m) | Goal B, true error (m) | Sideways per radian (m) |
|---|---|---|---|
| 1 | 0.059 | 0.035 | 0.000 |
| 2 | 0.098 | 0.120 | 0.000 |
| 3 | 0.092 | 0.094 | 0.000 |
| 4 | 0.023 | 0.114 | -0.008 |
| 5 | 0.126 | 0.094 | 0.000 |
| 6 | 0.086 | 0.038 | -0.011 |

No goal was aborted. The six runs have 2 to 7 separate turns on the spot, where
the round without slip had up to 16.

### The position offset stays

I had blamed the old map for the offset. That was wrong: on the corrected map
it is 0.040 m towards -x and 0.051 m towards -y. It is about the same on all
four simulators and does not depend on speed or on where the robot points.

The cause is how AMCL reads a map. It puts the centre of a cell half a cell
(0.025 m) further towards -x and -y than the map server and the planner do (see
`MAP_WXGX` in Nav2's `nav2_amcl/map/map.hpp`). The walls the robot sees from its
usual corner add about as much again. [map_offset.py](map_offset.py) checks this
without a simulator: it takes perfect scans at recorded true positions and finds
where AMCL's likelihood is highest.

| Map | Predicted offset, x and y (m) | Measured in missions (m) |
|---|---|---|
| Old | -0.001, -0.050 | -0.022, -0.061 |
| Corrected | -0.040, -0.042 | -0.040, -0.051 |

On the old map, the error in the drawing happened to cancel most of the shift
in x. The offset uses about 0.06 m of the 0.25 m allowed. I left it in place:
correcting it means giving AMCL a shifted copy of every map, and that would
change every robot already measured.

## Four older failing cells

[run_repeats.sh](run_repeats.sh) repeats four cells whose newest round did not
fully pass. It was written before any result, and all runs count. It ran at
revision `1f8d0d9c`.

| Cell | Last result | What was found | Change | Repeat |
|---|---|---|---|---|
| Bumperbot, `simple_office`, Gazebo | 2 of 3 (December 1) | At the lidar's height the room shows only a coffee table and four 3 cm chair legs. The 0.1 m map drew them about 10 to 16 cm too large on each side | Map redrawn at 0.05 m; the map generator now marks only the cells an outline passes through | 6 on Gazebo, 1 each on MuJoCo, PyBullet and Isaac |
| Oomwoo vacuum, two CELISCA rooms, Gazebo | 73.6 % cleaned (November 10; 85 % needed) | Bump marks closed the robot off in a corner for a few seconds. In that time it dropped every job it could not reach, 26 of 93 | Unreachable jobs go to the end of the queue and are tried again | 3 |
| Four-wheel-steer car, crab goal, Isaac | 1 of 3 (October 5) | One run ended 5.6° off heading where 5° is allowed, one gave up | None | 3 |
| ANYmal, trained walk, Isaac | 0 of 1 (December 23) | 0.057 m/s left in the second after the stop command, where 0.05 m/s is allowed | None | 3 |

The causes of the first two come from the old reports and an offline rebuild
of the map and of the cleaning plan. The runs did not confirm them.

| Cell | Result | Detail |
|---|---|---|
| Bumperbot office, [reports](office_nav/) | Gazebo 4 of 6, MuJoCo 0 of 1, PyBullet 1 of 1, Isaac 1 of 1 | Gazebo seeds 2 and 6 ended 16° and 37° off heading. MuJoCo stopped 0.35 m from a goal (0.25 m allowed) |
| Oomwoo vacuum, [reports](vacuum/) | 0 of 3 | 51 %, 54 % and 65 % cleaned; each run ended in an error, off the dock. [Second round](#on-gazebo-the-celisca-walls-held-from-one-side-only): 0 of 3 |
| Crab goal, [reports](crab/) | 3 of 3 | 0.03 to 0.06 m and under 4° |
| ANYmal, [reports](anymal/) | 2 of 3 | Run 2 still moved at 0.064 m/s and 0.13 rad/s after the stop |

**Office.** The regenerated map equals the committed one cell for cell. I took
that to clear the map, which was wrong: both leave out the same surfaces
([third round](#the-office-map-lacked-the-table-s-inner-panels)). The room is nearly empty at the height of the lidar.
With 60 beams per scan and its usual tolerance, AMCL lags behind the robot. An
offline replay of the recorded runs with all 360 beams, half the tolerance and
updates every 0.05 m lowers the median position error from 0.078 to 0.038 m,
and the 95th percentile from 0.148 to 0.062 m.

**Vacuum.** Two faults, neither of them the one suspected before:

1. *It reversed into what it touched.* The bumper runs all round the body and
   does not say which side was hit. The robot always backed away in reverse. In
   runs 1 and 2 the contact was behind it, so each attempt pushed it harder
   against the obstacle. The wheels slipped, its position estimate drifted by
   0.3 to 0.7 m, and after three attempts it gave up. The simulator's true
   positions show this.
2. *It reported obstacles that were not there.* Run 3 logged 17 "stalls", all
   false: the true positions show the robot was moving. Each one put a false
   obstacle on its map and closed off passages. Why they fired is only partly
   known. The check compared scans with the map position, which jumps when
   AMCL corrects it. Replaying such jumps offline triggers it in only 1 to 3 %
   of cases, too seldom to explain all 17. These runs recorded no scans, so
   the rest is open.

### Second rounds, fixed before any result

All runs count and the limits are unchanged. Both rounds have run.

- [run_office_repeat.sh](run_office_repeat.sh): the office with the AMCL
  settings above, for this robot in this room only. Gazebo seeds 1 to 6,
  MuJoCo 1 to 3, PyBullet and Isaac 1 each.
- [run_vacuum_repeat.sh](run_vacuum_repeat.sh): three runs in the same two
  CELISCA rooms. A run passes with at least 85 % of the reachable floor
  cleaned and the robot back on its dock within 0.10 m and 10°. The robot now
  reverses only where the lidar shows room behind it. Otherwise it drives
  forward or turns to an open side first, but never forward after a cliff or a
  stall. The stall check uses wheel odometry instead of the map position and
  needs two agreeing scans. Offline it still catches 476 of 476 real stalls,
  0.2 s later than before. This round records scans, positions and contacts.

<a id="the-office-map-lacked-the-table-s-inner-panels"></a>
### The office map lacked the table's inner panels

The second office round ran on December 27 at revision `2597dfd5`
([reports](office_amcl/)). The worst error is the larger one of the two scored goals,
against the simulator's true pose; 0.25 m is allowed.

| Simulator | Passed | Worst error | Failed runs |
|---|---|---|---|
| Gazebo | 5 of 6 | 0.05 to 0.13 m in the runs that passed | Seed 1: 0.99 m |
| MuJoCo | 3 of 3 | 0.04 to 0.14 m | |
| PyBullet | 1 of 1 | 0.09 m | |
| Isaac | 0 of 1 | | Seed 1: 0.74 m |

The settings helped but did not remove the fault. The recorded scans show why.
The coffee table has shelf panels inside its outline. The lidar sees them
through the open sides. The map generator fills the free space from outside, so
it left everything inside the outline "unknown", panels included. The scans
then disagreed with the map near the only large object in the room.

[replay_office.py](replay_office.py) runs a copy of AMCL on the recorded
odometry and scans of nine runs, six times each, and counts the replays whose
error rises above 0.25 m. "Panels" adds the inner panels to the map.

| Settings | Saved map | With panels |
|---|---:|---:|
| This room's settings | 12 of 54 | 0 of 54 |
| AMCL defaults | 31 of 54 | 44 of 54 |

Two things changed, one kept:

- The [map generator](../../../../src/robot_lab_maps/tools/generate_occupancy_map.py)
  now also draws surfaces inside an outline when free or unknown space touches
  them. Solid cores stay unknown.
- The office map gains 59 occupied cells inside the table. No free cell
  changed. They come from the mesh mask saved on December 26, so Gazebo was not
  started again.
- The AMCL settings of the second round stay as they are.

**Third round, fixed before any result.**
[run_office_map_repeat.sh](run_office_map_repeat.sh) repeats the office with the
new map: Gazebo seeds 1 to 6, MuJoCo and Isaac 1 to 3, PyBullet 1. All runs
count and the limits are unchanged.

**All 13 pass** ([office_panels/](office_panels/), revision `310fcc02`, December 28):

| Simulator | Passed | Largest goal error (m) | Longest stop (s) |
|---|---:|---:|---:|
| Gazebo | 6 of 6 | 0.121 | 0.44 |
| MuJoCo | 3 of 3 | 0.157 | 0.14 |
| Isaac | 3 of 3 | 0.109 | 0.23 |
| PyBullet | 1 of 1 | 0.109 | 0.15 |

<a id="on-gazebo-the-celisca-walls-held-from-one-side-only"></a>
### On Gazebo the CELISCA walls held from one side only

The second vacuum round ran on December 27 ([reports](vacuum_backoff/)): 0 of 3.

| Run | Cleaned | End |
|---|---|---|
| 1 | 59.2 % | Stopped with "Stuck", off the dock |
| 2 | 59.5 % | Stopped with "Stuck", off the dock |
| 3 | No report | Timed out after 60 minutes |

The cleaning logic is not the cause. The robot has a radius of 0.165 m, but its
centre came within 0.036 m of the same wall in run 1 and 0.025 m in run 2. In
run 3 it passed right through that wall, then stood behind it for 26 minutes.

Gazebo's collision engine lets a cylinder touch a triangle only from the side the
triangle faces. A test with that engine alone gives no contact from the back at
any distance. In this lab model the wall's triangles face away from the room.
[check_wall_faces.py](../../../../src/robot_lab_maps/tools/check_wall_faces.py)
measures how many of the wall faces that a robot can reach face the wrong way:

| Collision model | Facing away |
|---|---|
| `celisca_floor_1_furniture` | 69 to 76 % |
| `celisca_floor_2_furniture` | 59 to 64 % |
| `celisca_floor_1`, `celisca_floor_2` | 10 to 14 % |
| `celisca_floor_1_detailed`, `celisca_floor_2_detailed` | 0.5 to 2 % |

For Gazebo the launcher now adds each triangle a second time, facing the other
way. This is on for all eight CELISCA maps (`two_sided_collisions` in
`sim_maps.yaml`). The stored models and the other simulators are unchanged.
Earlier Gazebo runs in these labs may also have slipped into walls; I have not
rechecked them.

**Third round, fixed before any result.** [run_vacuum_walls.sh](run_vacuum_walls.sh)
holds the rules below. The wall model changed again before it finished; the pushes and
room runs since then are in the [December 29 to 31 review](../repeats-2026-12-29/README.md#vacuum-wall-contact).

1. The robot drives against that wall for 15 s, once with the old walls and once
   with the new ones. With the new walls its centre must stay at least 0.15 m
   away. With the old ones it should fail, or this test proves nothing.
2. The same three room jobs, with the same limits: at least 85 % of the reachable
   floor, and back on the dock within 0.10 m and 10°.
3. The speed of the simulation is compared between the two pushes, because the
   walls now have twice as many triangles.

## Stretch 3 fetch in a walled room

[stretch_fetch/](stretch_fetch/) repeats the fetch mission with the new Nav2
limits: drive to a table, pick up a block, carry it with Nav2 and put it on a
second table. PyBullet passed twice and Isaac once. The robot's pose came from
the simulator, not from localization. The pick-up code is the one of revision
`97865654` (checksum in `pick-node.sha256`).

## Drives

[drives/](drives/) holds 22 one-run screens on `nav_empty`: 16 drives (ten
on Gazebo, six on Isaac) and six command-loss stops of the cars (three on
MuJoCo, three on PyBullet). All pass.

Two more were queued by mistake. The launcher refused Stretch 3 on Gazebo and
on MuJoCo, because the robot is not supported there. They are not results and
are not indexed.

## Work on the host during these rounds

Small single-threaded checks ran at low priority beside the fetch runs and the
end of the odometry round (about 07:45 to 07:59 and 08:12 to 08:20). All of
those runs passed.

Two short, low-priority analyses of recorded files ran beside a training, not
beside a mission.

## Reproduce

```bash
OUT=<folder> CELLS="gazebo:1 mujoco:1 pybullet:1 isaac:1" docs/status/evidence/v13-failing-cells-2026-12-26/run_calibration.sh
OUT=<folder>/nav docs/status/evidence/v13-failing-cells-2026-12-26/run_stretch.sh
OUT=<folder> docs/status/evidence/v13-failing-cells-2026-12-26/run_odometry.sh
OUT=<folder> docs/status/evidence/v13-failing-cells-2026-12-26/run_limits.sh
OUT=<folder> docs/status/evidence/v13-failing-cells-2026-12-26/run_skid_tiago.sh
OUT=<folder> docs/status/evidence/v13-failing-cells-2026-12-26/run_map.sh
OUT=<folder> docs/status/evidence/v13-failing-cells-2026-12-26/run_repeats.sh
docs/status/evidence/v13-failing-cells-2026-12-26/run_office_repeat.sh
docs/status/evidence/v13-failing-cells-2026-12-26/run_vacuum_repeat.sh
docs/status/evidence/v13-failing-cells-2026-12-26/run_vacuum_walls.sh
docs/status/evidence/v13-failing-cells-2026-12-26/run_tiago_turns.sh
docs/status/evidence/v13-failing-cells-2026-12-26/run_tiago_isaac_turns.sh
docs/status/evidence/v13-failing-cells-2026-12-26/run_turtlebots.sh
python3 docs/status/evidence/v13-failing-cells-2026-12-26/map_offset.py 8 <folder with the Waffle traces>
BODY="1.10 0.50" OUT=<folder> CELLS="mujoco:unitree_b2:nav_obstacle:1" docs/status/evidence/v4-terrain-nav-moe-2026-12-25/run_round.sh
```
