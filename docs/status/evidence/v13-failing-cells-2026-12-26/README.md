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
| Stretch 3, `nav_obstacle`, Isaac | 4/4 in the stopped round, 6/6 with working limits |
| Stretch 3, `nav_obstacle`, PyBullet | 2/4 in the stopped round, 3/6 with working limits, 6/6 with corrected odometry |
| TurtleBot 4 standard and lite, `nav_obstacle`, PyBullet, corrected odometry | 2/2 |
| Stretch 3 fetch in a walled room, PyBullet and Isaac | 3/3 |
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

## Reproduce

```bash
OUT=<folder> CELLS="gazebo:1 mujoco:1 pybullet:1 isaac:1" docs/status/evidence/v13-failing-cells-2026-12-26/run_calibration.sh
OUT=<folder>/nav docs/status/evidence/v13-failing-cells-2026-12-26/run_stretch.sh
OUT=<folder> docs/status/evidence/v13-failing-cells-2026-12-26/run_odometry.sh
BODY="1.10 0.50" OUT=<folder> CELLS="mujoco:unitree_b2:nav_obstacle:1" docs/status/evidence/v4-terrain-nav-moe-2026-12-25/run_round.sh
```
