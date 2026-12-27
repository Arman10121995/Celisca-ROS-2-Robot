# PR2 and TIAGo on Isaac: the arm stopped the base

**State on December 27, 2026: the round has run. The fix works for the PR2, which
now drives at 99 % of the commanded speed. It does not help TIAGo.**

## Cause

On Isaac the PR2 reached about half its commanded speed. Its motors are not too
weak. TIAGo hardly turned at low speed, and I suspected the same cause.

The lab does not let a base drive while its arm moves. Any arm joint faster
than 0.01 rad/s counts as moving. A base that accelerates rocks the arm it
carries, so on Isaac a held arm swayed faster than that limit. The base was
stopped, the arm settled, the base drove again, and so on.

I compared each sudden stop in the recorded missions with the arm's motion,
using the interlock's own rule:

| Robot, simulator | Sudden stops that follow arm motion | Largest arm deflection |
|---|---|---|
| PR2, Isaac, seed 1 | 24 of 24 | 0.007–0.010 rad for both seeds |
| PR2, Isaac, seed 3 | 27 of 27 | |
| PR2, PyBullet | 0 of 6 | no arm motion |
| TIAGo, Isaac | 4 of 5 | 0.016–0.020 rad |

While TIAGo was almost standing, its arm was over the limit 40 % of the time.
That looked like the cause of its slow turns too. The [round](#result) shows that
it is not.

## Fix

`DriveHold` in
[urdf_articulation.py](../../../../src/robot_lab_utils/robot_lab_utils/urdf_articulation.py)
stores the arm's position when driving starts with the arm at rest. A joint
that sways may then move up to 0.05 rad (5 mm for a slide, 0.008 for grippers
and coupled joints) from there without stopping the base. A commanded arm still
stops it. The rule can only allow more than before, never less. Codex's F100
adapter already worked this way.

Only the Isaac bridge uses it. MuJoCo and PyBullet are unchanged.

EVE R3 also stops often on Isaac, but there the robot falls over. That is a
different fault ([EVE round](../r36-eve-2026-12-26/README.md)).

## Round, fixed before any result

[run_all.sh](run_all.sh) builds the Isaac bridge, then runs both robots. Every
run counts.

1. Drive check on `nav_empty` at 60 % of the standard speeds; the PR2 also goes
   sideways. The check passes at half the commanded forward speed. The fix
   counts as confirmed only at 80 % or more, since the PR2 passed at 56 %
   before.
2. Arm screen with the usual limits: each joint moves and returns, and Stop and
   a lost heartbeat hold it.
3. Three missions on `nav_obstacle`, seeds 1 to 3, with the robot radius used
   before (PR2 0.58 m, TIAGo 0.30 m). A goal passes with a true error of 0.25 m
   or less. Before the fix the PR2 passed 3 of 3 and TIAGo 0 of 3.

## Result

The round ran on December 27 ([reports](results/)). Speeds are true speeds
from the simulator.

| Check | PR2 | TIAGo |
|---|---|---|
| Straight, 0.24 m/s commanded | 0.237 m/s (99 %; 56 % before) | 0.125 m/s (52 %) |
| Arcs, 0.5 rad/s commanded | 0.39 and 0.38 rad/s | 0.14 and 0.17 rad/s |
| Turn on the spot, 1.0 rad/s commanded | 0.09 rad/s | 0.26 rad/s |
| Arm screen | Passed | Failed on the two gripper fingers only |
| Missions | 2 of 3 | 0 of 3 |

**PR2: confirmed.** The predeclared 80 % is met. In seed 3 the second goal ended
0.11 m from the target but 73° off heading. The base also stood still for seconds
at a time in all three missions. The arm was at rest then, so this is another
fault. Its [casters blocked the base](../r36-pr2-casters-2026-12-27/README.md);
that is changed in code and a round is queued.

**TIAGo: not confirmed.** Nav2 gave up on all six goals. Each time the robot
was within 0.11 m of the target, but still 3° to 82° off heading, and this robot's
navigation asks for 2.9°. It turns at the same rate as before the
change, always about 0.1 to 0.15 rad/s below the command. A steady shortfall is
not what an interlock produces. A
[probe of the wheels](../v13-failing-cells-2026-12-26/run_tiago_isaac_turns.sh)
is queued.

**TIAGo's fingers** failed because of the screen, not the robot. They start 5 mm
from their upper limit, so the first test move was only 0.4 mm. It ended before
the screen saw the base locked, which it also checks. All other joints, Stop and
the lost heartbeat passed. The screen now moves a joint down first when less than
half of the test step is left above it. TIAGo's screen has not run again since.
