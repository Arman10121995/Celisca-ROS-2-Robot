# Where the dogs stop on a hill goal (January 1, 2027)

**Status: cause found, fix written, its round is queued.** Nothing below changes a robot yet.

With [stiffer foot contacts on MuJoCo](../r12-mujoco-foot-creep-2026-12-31/README.md) 21 of 26 hill missions stop
within 0.25 m of both goals. Four of the five misses are dogs at the second goal, which lies beside an obstacle. One
of them (A1, seed 3) [fell on a slope](../r12-mujoco-foot-creep-2026-12-31/README.md#results-of-the-round) 3.9 m away, a different problem. The other three walked to the goal with a good
position estimate and stopped too early.

## Cause

Two allowances add up:

1. The planner may end the path up to 0.10 m from the goal when the goal itself has little room
   (`GridBased.goal_shift`).
2. The goal checker measures to the **end of the path** and stops the robot as soon as it is within 0.15 m of it.

So a dog can stop 0.25 m from the goal by its own estimate, which is the whole allowance, and any estimate error is
on top. That is what the three runs show (distance to the second goal, in metres; the robot still coasts a little
after the last command):

| Mission (MuJoCo, 15° hills) | Path ends | Estimate at the last command | Truth at the last command | Truth at rest |
|---|---|---|---|---|
| Go2, seed 2 | 0.10 from the goal | 0.24 | 0.29 | 0.27 |
| A1, seed 2 | 0.10 | 0.28 | 0.29 | 0.26 |
| B2, seed 2 | 0.10 | 0.25 | 0.25 | 0.27 |

The commands end the moment the robot enters the tolerance, in every mission of the dogs. The passing ones also lose
0.1–0.2 m this way. [arrival.py](arrival.py) prints this for a directory of mission bags.

The G1's miss (25° hills, seed 2, 0.253 m) has another cause: it turns to the goal heading on the spot and drifts
0.1 m while it turns.

## Fix

A smaller tolerance alone is risky: these robots cannot turn on the spot, so one that passes a small circle has to
walk a loop to try again. Instead the robot walks on inside the tolerance and stops at its closest approach.
`robot_lab_controller::ClosestApproachGoalChecker` reports the goal reached when the robot, already within the
tolerance,

- is within 0.05 m of the end of the path, or
- is moving away from it again (by 0.01 m), or
- has come no nearer for a second, or
- gets a replanned path that ends elsewhere near the goal, so it never sets out on a loop.

The plugin is in the source tree and has unit tests, but no robot uses it until
[closest_approach.patch](closest_approach.patch) selects it for the robots that plan forward arcs (Go2, A1 and B2).
Robots that turn to a goal heading keep Nav2's checker.

## Rules, fixed before the round

[run_all.sh](run_all.sh) runs the 41 missions of [cells.txt](cells.txt) twice, before and after the patch, with the
same build and goals: 23 on MuJoCo, 11 on Gazebo (Go2) and 7 on Isaac (A1, B2).

1. A mission passes if the script passes it, both goals are within 0.25 m of truth and the robot stops in under 1.0 s.
2. The change stays if more missions pass than before and no robot on any simulator passes fewer.
3. If a robot does pass fewer on a simulator, its lost missions run three times with each setting. It keeps the old
   checker if the new one still passes fewer.
4. Every run counts.
