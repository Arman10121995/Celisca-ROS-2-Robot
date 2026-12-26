# PR2 and TIAGo on Isaac: the arm stopped the base

**State on December 26, 2026: cause found, fix written and unit-tested. The
simulator round is queued and has no result yet.**

## Cause

On Isaac the PR2 reached about half its commanded speed, and TIAGo hardly
turned at low speed. The motors are not too weak.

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
That probably explains its slow turns too; this round tests it.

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
