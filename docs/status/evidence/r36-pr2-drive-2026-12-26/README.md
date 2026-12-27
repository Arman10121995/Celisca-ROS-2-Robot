# PR2 on its driven casters (R3.6)

**State on December 27, 2026: the PR2 drives, navigates and moves all 20 lab
joints on MuJoCo, PyBullet and Isaac. The repeat passed everything it covered.
One thing is open: on Isaac the base reaches only about half the commanded
speed. The fix for that has its own queued round.**

`asset_pr2_drive` drives the Willow Garage PR2. Each of its four casters turns
about a vertical axis and carries two driven wheels, so the base moves in any
direction. `asset_pr2` stays installed as the variant with a fixed base.

## What comes from the source and what the lab added

| Part | Source | Added by the lab |
|---|---|---|
| Model | `ankurhanda/robot-assets`, pinned revision `24b61c71`. The repository states no license | transmissions, safety controllers and calibration entries removed |
| Casters | 6.5 N·m steering and 7 N·m per wheel | speed caps 0.3 m/s and 0.4 rad/s, 0.25 m/s² and 0.4 rad/s² |
| Shoulder lift | 30 N·m motor | 80 N·m, see below |
| Other joints | position ranges, torque and speed limits | lab position servos; forearm and wrist rolls take a speed |
| Sensors | link positions | 360° lidar at the base laser, IMU, head depth camera |

**Shoulder lift.** On the real PR2 a spring mechanism carries the weight of
each arm. The source model does not contain it. There the arm weighs up to
49 N·m at the shoulder, more than the 30 N·m motor in 63 % of the arm postures
sampled. The driven variant adds 50 N·m for the spring. The fixed variant keeps
the source limit and starts with folded arms, which it can hold.

**Casters.** The caster axis passes midway between its two wheels. To steer,
the two wheels turn at different speeds and roll around that axis instead of
scrubbing on the floor. A change of direction by 90° takes up to 0.8 s, and the
robot waits for it.

**Spawn height on PyBullet.** Building this robot showed a fault that affected
others too. The spawner lifted a robot by the lowest corner of its link boxes,
and these boxes can be much larger than the link. The PR2 would have dropped
23 cm at every start, TIAGo 10 cm, EVE R3 5 cm and Stretch 3 2 cm. The spawner
now measures the lowest point itself. TIAGo and Stretch 3 rounds before this
date started with that drop.

## Checked so far

- Both spawners build the model, and its mass matches the source (265.04 kg).
- Unit tests cover the caster drive and the model preparation.
- With folded arms the robot stays within 0.36 m ahead and 0.45 m to each side.

The first round ran at revision `56c9f2b3`; results are below.

## Predeclared rounds

`run_screens.sh` runs these on MuJoCo, PyBullet and Isaac. Every run counts.

1. `pr2_probe.py` (MuJoCo and PyBullet): drive forward, back, sideways,
   diagonally and in a curve, then drive with the arms out and the torso
   raised. It is stepped by hand, so host load has no effect.
2. Arm screen: each joint moves and returns, Stop holds it, and a lost
   heartbeat holds it.
3. Drive check on `nav_empty` at 60 % of the standard speeds with a sideways
   phase at 0.3 m/s.
4. Three missions on `nav_obstacle`, seeds 1 to 3, robot radius 0.58 m.
   A goal passes with a true error of 0.25 m or less.

## First round

| | MuJoCo | PyBullet | Isaac |
|---|---|---|---|
| Probe | pass | pass | not planned |
| Arm screen, 20 joints | **fail**: both wrist rolls | pass | pass |
| Drive check | pass | pass | pass, but slow |
| Missions on `nav_obstacle` | **0 of 3** | **2 of 3** | 3 of 3 |

Reports are in [results/](results/).

**Missions.** I added the PR2's navigation settings but did not rebuild the
package that installs them. Nav2 does not report a missing file and used its
defaults. All three MuJoCo missions and the first PyBullet mission ran that
way, and those are the four that failed. The file was linked in at 22:34:05.
All five missions started after that passed, with true errors of 0.17 m or
less. The four failures stay in the record.

**Wrist rolls on MuJoCo.** At a commanded 0.3 rad/s they crept at 0.04 rad/s
or less and did not follow a change of direction. These links are very light.
The servo was so stiff that it hit its torque limit at every step with the
sign flipping, so on average the joint stood still.

**Speed on Isaac.** The base reached 0.135 of 0.24 m/s forward and 0.154 of
0.3 m/s sideways. The drive check asks for half. MuJoCo and PyBullet reach
over 90 % forward. TIAGo is also slow on Isaac. The cause was found later: the
swaying arm kept stopping the base
([cause, fix and queued round](../r36-isaac-drive-hold-2026-12-26/README.md)).

## Repeat, fixed before any result

[run_repeat.sh](run_repeat.sh) uses the same limits, and all runs count. It
covers MuJoCo in full, all three PyBullet missions and the Isaac arm screen.
Two things change:

- The navigation settings are installed. The script stops if they are missing.
- The four forearm and wrist rolls get a softer speed servo: torque limit
  divided by speed limit. On MuJoCo they also get rotor inertia, 0.05 kg·m² for
  the forearms and 0.02 kg·m² for the wrists. The source states none, so these
  are the lab's estimates. Hand-stepped tests in several arm postures then
  follow the command both ways.

## Repeat, December 27

Every check passed, at revision `f921b646`. Reports are in
[results/repeat/](results/repeat/).

| | MuJoCo | PyBullet | Isaac |
|---|---|---|---|
| Probe | pass | not repeated | not planned |
| Arm screen, 20 joints | pass | not repeated | pass |
| Drive check | pass | not repeated | not repeated |
| Missions on `nav_obstacle` | **3 of 3** | **3 of 3** | not repeated |

**Missions.** The largest true error of a goal was 0.16 m on MuJoCo and 0.11 m
on PyBullet, with a limit of 0.25 m. After a cancel the robot stopped within
0.8 s.

**Roll joints.** All four now turn at the commanded 0.3 rad/s on MuJoCo, within
0.02 rad/s, in both directions. On Isaac they reach 0.16 to 0.18 rad/s, as in
the first round. The screen divides by wall-clock time and Isaac runs slower
than the wall clock, so these two numbers do not give the true joint speed. The
screen's limits allow for that.

**Speed.** The drive check on MuJoCo reached 0.232 of 0.24 m/s forward and
0.231 of 0.3 m/s sideways, the same as before.
