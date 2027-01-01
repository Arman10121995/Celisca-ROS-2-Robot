# Where the dogs stop on a hill goal (January 1, 2027)

**Status: adopted for the Go2, A1 and B2. The corrected version passed 34 of 41 missions, the old goal checker 31.**
The three missions the Go2 lost on Gazebo passed 9 of 9 repeats with either checker, so for the Go2 on Gazebo no
difference is shown.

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

Measured later the same day with [spin_drift.py](spin_drift.py) on the recorded missions: on MuJoCo and Isaac the G1
drifts up to 0.08 m per radian turned on the spot, mostly 0.02–0.05 m, and the direction differs between maps and
turning directions. A fixed correction of the turn command would therefore not help, and the miss stays. On PyBullet
it drifts forward by 0.07–0.12 m per radian in both turning directions, on flat ground too. That was measured with
the shortened clock stamps, and the
[repeat with correct stamps](../r12-pybullet-clock-2027-01-01/README.md#why-missions-fail) shows the same: 0.08 to 0.12 m per radian.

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

## First round

January 1, 2027, one run per goal and setting ([reports](reports/)). Passed missions:

| Robot | Simulator | Missions | Before | After |
|---|---|---|---|---|
| Go2 | Gazebo | 11 | 9 | 11 |
| Go2 | MuJoCo | 12 | 11 | 12 |
| A1 | MuJoCo | 7 | 6 | **5** |
| A1 | Isaac | 3 | 0 | 2 |
| B2 | MuJoCo | 4 | 3 | 3 |
| B2 | Isaac | 4 | 2 | 2 |
| **Total** | | **41** | **31** | **35** |

Seven missions were gained and three lost. In all three the second drive was aborted, which happened once before the
change.

- **A1 on MuJoCo (25° hills, seed 2) and B2 on MuJoCo (15° hills, seed 2): caused by the new checker.** Both robots
  were 0.10 m and 0.05 m from the goal by truth, inside the tolerance, and were still walking nearer. The goal is beside an
  obstacle. Either the once-a-second replan failed there, or the path follower saw a collision ahead. Nav2 gave up the
  drive, and its recoveries failed in the same place. The old checker would have stopped the robot before that.
- **B2 on Isaac (15° hills, seed 1): not caused by it.** The robot circled the goal and never came within 0.15 m of
  the path's end, so neither checker could have stopped it.

Of the three other misses, the A1 on Isaac (seed 1) is an abort with a position error of up to 0.5 m. It was aborted
before the change too. The A1 on MuJoCo (seed 2) missed by 2 cm and the B2 on Isaac (seed 2) missed its first goal by
0.16 m.

By rule 2 this version does not stay, because the A1 passes fewer on MuJoCo. Rule 3 would repeat that one mission
three times. The cause is known and is a fault, so it is corrected instead.

## Corrected version

- The checker remembers an approach that was broken off inside the tolerance. If the drive resumes to about the same
  goal, it counts as arrived.
- If a replan fails for a goal that already had a plan and the robot is within `GridBased.arrived_distance` (0.15 m)
  of that plan's end, the planner returns a path that ends at the robot. The checker accepts that as arrival. Further
  away the failure is reported as before.

Neither widens the goal tolerance. Unit tests cover the checker; the planner's part has only been compiled so far.

[run_fixed.sh](run_fixed.sh) builds it, applies [arrived.patch](arrived.patch) on top of the first patch and drives
the same 41 missions. Rules 1 to 4 apply unchanged, against the "before" half above. In particular, a robot that again
passes fewer on a simulator gets its lost missions repeated three times with each setting.

The flat missions of the Go2 and the A1 do not use this checker. The Go2's is not like for like either, because the
[turn-first setting](../v13-go2-turn-first-2027-01-01/README.md) may have changed by then. All other missions run with
the same foot contacts as before.

### Results

January 1, 2027, the same 41 goals, one run each. "Before" is the half of the first round above.

| Robot | Simulator | Missions | Before | Corrected |
|---|---|---|---|---|
| Go2 | Gazebo | 11 | 9 | **8** |
| Go2 | MuJoCo | 12 | 11 | 12 |
| A1 | MuJoCo | 7 | 6 | 6 |
| A1 | Isaac | 3 | 0 | 1 |
| B2 | MuJoCo | 4 | 3 | 4 |
| B2 | Isaac | 4 | 2 | 3 |
| **Total** | | **41** | **31** | **34** |

No drive was broken off within the tolerance any more, which was the fault of the first version. The A1 and the B2
pass as many or more on both simulators, so they keep the checker by rule 2. The Go2 on Gazebo gained two goals
(seeds 2 and 7) and lost three (seeds 3, 6 and 8, at 0.328, 0.270 and 0.252 m), so rule 3 applies to it:
[run_repeats.sh](run_repeats.sh) drives the three lost goals three times with each checker.

Two misses on Isaac were not near ones. The A1's seed 1 ended 0.58 m away; it passes once the terrain has
[the friction the world declares](../r12-isaac-terrain-friction-2027-01-01/README.md), which Isaac had not applied.
The B2's seed 2 reached both goals but took 14 s to stop. That did not recur in the next run of the same goal (0.29 s),
and its cause is not known.

### Repeats of the lost goals

January 1, 2027, the Go2's seeds 3, 6 and 8 on Gazebo, three runs each ([reports](reports/repeats/)):

| Checker | Passed | Error at the second goal, mean | Largest |
|---|---|---|---|
| New | 9 of 9 | 0.159 m | 0.231 m |
| Old | 9 of 9 | 0.186 m | 0.224 m |

The new checker does not pass fewer, so by rule 3 the Go2 keeps it on Gazebo too. The losses in the 41 missions were
scatter from run to run, and the two gains there (seeds 2 and 7) may be as well: they were not repeated. The largest
error is no smaller with the new checker. On all robots together the gain is three missions in 41, one run each.

**Decision:** `navigation.launch.py` uses the new checker, and the planner's `arrived_distance`, for every robot that
plans forward arcs.

## What is left

The checker now lets the dogs walk to the nearest point of their path's end, and that point is the limit. The path
may end 0.10 m from a goal beside an obstacle, the dogs pass its end 0.11–0.16 m to one side because they only walk
forward and turn, and they walk on for 3–7 cm. A [sidestep to the goal](../r12-sidestep-2027-01-01/README.md) is meant
to remove the second part.
