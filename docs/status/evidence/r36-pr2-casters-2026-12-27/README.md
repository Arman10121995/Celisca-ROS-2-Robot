# PR2 on Isaac: the casters blocked the base

**State on December 31, 2026: the fix is confirmed. Isaac meets all three marks,
and MuJoCo and PyBullet are no worse than before. The PR2 passes 3 of 3 missions
on each of the three simulators.**

## Cause

In the [drive-hold round](../r36-isaac-drive-hold-2026-12-26/README.md) the PR2
reached its commanded speed on Isaac, but it still stood still for several
seconds at a time during the missions. The recorded link positions show the arm
at rest, so the interlock did not stop it. Two faults in the caster control did.

1. **Steering limit straight ahead.** The casters could turn to ±180°. A caster
   that rolls backwards straight ahead stands at 180°, right on that limit. A
   small correction pushed the wanted angle past it, so the controller chose the
   angle half a turn away and all casters swung round.
2. **The controller did not look at the real angle.** It took its own commanded
   angle as reached. Isaac runs at about 0.4 of real time, so the real casters
   were far behind. The controller then drove the wheels while the front casters
   stood sideways, and the base was blocked while they crept round. In seed 1
   that took 8 s.

## Fix

- The limit is now ±270°, so straight ahead lies well inside the range in both
  rolling directions. This applies to every simulator.
- On Isaac the controller reads the measured caster angles. The wheels start only
  when every caster is within 0.1 rad of its commanded angle and stop again
  above 0.35 rad. Meanwhile each wheel pair keeps rolling its caster round.

Replaying the recorded commands with the new limit gives this waiting time. The
replay uses the ideal caster speed, so it covers only the first fault.

| Isaac mission | Commanded time | Waiting, ±180° | Waiting, ±270° |
|---|---|---|---|
| Seed 1 | 151 s | 12.7 s | 5.7 s |
| Seed 2 | 292 s | 41.2 s | 31.2 s |
| Seed 3 | 214 s | 43.1 s | 33.7 s |

The code is `FourWheelSteerDrive` in
[drive_kinematics.py](../../../../src/robot_lab_utils/robot_lab_utils/drive_kinematics.py).

## Round, fixed before any result

[run_all.sh](run_all.sh) writes the new limit into the PR2 profile and builds the
Isaac bridge. It then drives the PR2 on Isaac, MuJoCo and PyBullet, because the
limit changes on all three. Every run counts.

1. Drive check on `nav_empty` at 60 % of the standard speeds, with sideways
   motion. Forward speed must be at least 80 % of the command on each simulator.
2. On Isaac, turning on the spot must average at least 0.2 rad/s, half of the
   PR2's own limit. Before the fix it averaged 0.094 rad/s; MuJoCo reached 0.213.
3. Three missions on `nav_obstacle`, seeds 1 to 3, robot radius 0.58 m. A goal
   passes with a true error of 0.25 m or less. Before the fix Isaac passed 2 of
   3; MuJoCo and PyBullet passed 3 of 3.

The fix counts as confirmed if Isaac meets all three and MuJoCo and PyBullet are
no worse than before.

## Result

Isaac and PyBullet ran on December 28 ([reports](results/)), MuJoCo on December 31
([reports](results/mujoco/)). Speeds are averages by simulator truth; the
commands were 0.24 m/s forward and 0.3 m/s sideways.

| | Isaac | PyBullet | MuJoCo |
|---|---|---|---|
| Forward | 0.237 m/s | 0.240 m/s | 0.232 m/s |
| Turning on the spot | 0.276 rad/s (0.094 before) | 0.337 rad/s | 0.219 rad/s (0.213 before) |
| Sideways | 0.276 m/s | 0.273 m/s | 0.232 m/s |
| Missions | 3 of 3 (2 of 3 before) | 3 of 3 | 3 of 3 |
| Largest goal error | 0.121 m | 0.146 m | 0.131 m |

**MuJoCo needed a third start.** On December 28 and in the first run of
December 31 the robot never appeared.
The driven PR2 takes its arm servos from the variant that is fixed to the world.
On December 27 that variant got a list of links whose contact with the fixed base
MuJoCo should ignore. `run_all.sh` rebuilt the driven profile and copied the list
into it. The spawner then packed the driving base into an extra body, and MuJoCo
allows a freely moving base only at the top level.

The generator now drops the list for the driven PR2, and the spawner refuses it
on any robot that is free to move. Both are covered by tests. No other installed
profile has this combination. [run_mujoco_corrected.sh](run_mujoco_corrected.sh)
then ran the MuJoCo part with the marks above.
