# The G1 holds its goal while it turns there (January 1, 2027)

**Status: adopted for the G1 on January 2. 22 of 24 missions pass, 17 in the recorded runs before, without a fall**
([results](#results)). The [rules](#rules-fixed-before-the-round) were fixed before any mission ran with the change.

## Cause

On the PyBullet hills the G1 passes 1 of 6 missions ([rate round](../r12-pybullet-g1-rate-2027-01-01/README.md)). In five
of its six goal misses it comes within 0.12 m of the goal and then moves 0.14–0.31 m while it turns on the spot to the
requested heading.

The robot knows this. In the same six misses its own estimate ends 0.16–0.31 m from the goal, outside the 0.12 m
tolerance in every one:

| Mission | Goal | Truth to goal | Estimate to goal |
|---|---|---|---|
| seed 1, run 1 | A | 0.32 m | 0.31 m |
| seed 1, run 2 | A | 0.31 m | 0.29 m |
| seed 2, run 1 | A | 0.34 m | 0.16 m |
| seed 2, run 2 | A | 0.32 m | 0.17 m |
| seed 2, run 2 | B | 0.31 m | 0.29 m |
| seed 3, run 1 | A | 0.26 m | 0.29 m |

Nav2 reports these goals as reached because its goal checker is stateful: once the position was good it looks only at the
heading.

## Change

- `robot_lab_controller::GoalLatchingRPP` gets the parameter `FollowPath.hold_speed` (0 = off, the default). While the
  robot turns to the goal heading and its estimate is outside the real tolerance, it also steps straight back to the
  goal, until it is within half the tolerance. It does so only when its footprint is free along that line; otherwise it
  follows the path as before. [hold.patch](hold.patch)
- The G1 uses it and sets `general_goal_checker.stateful: false`, so position and heading have to be right at the same
  time. [g1.patch](g1.patch)

The correction uses the estimate. It cannot remove an error the estimate does not see (seed 2, goal A: 0.17–0.18 m).

## Rules fixed before the round

1. **Speed.** The [step probe](../r12-sidestep-2027-01-01/sidestep_probe.py) runs at 0.3 and 0.4 m/s on PyBullet, MuJoCo
   and Isaac. The round uses the lower speed at which every direction covers at least half of the commanded distance on
   all three ([choose_speed.py](choose_speed.py)). If neither does, there is no round.
2. **Missions.** 24 missions ([cells.txt](cells.txt)) against the latest recorded runs of the same goals:

   | Simulator | Missions | Baseline |
   |---|---|---|
   | PyBullet | flat and hills, 3 seeds, each twice (12) | 1000 Hz runs of the rate round |
   | MuJoCo | both hill maps, 3 seeds (6) | [heightfield round](../r12-heightfield-feet-2027-01-01/README.md) |
   | Isaac | both hill maps, 3 seeds (6) | [terrain friction round](../r12-isaac-terrain-friction-2027-01-01/README.md), `after` |

3. **Pass.** The script passes, both goals end at most 0.25 m from truth and the robot stops in under 1.0 s. Every run
   counts.
4. **Verdict.** The G1 keeps the setting if more of its missions pass in total and no simulator passes fewer. If a
   simulator passes fewer, its lost missions are repeated three times with and three times without the setting, and the
   setting stays only if they pass at least as often with it. A fall while stepping back counts as a failure.

## Results

**Speed.** At 0.3 m/s every direction covers at least 60 % of the commanded distance on all three simulators, at 0.4 m/s
at least 64 %. The round used 0.3 m/s ([probe](probe/speed.txt)).

**Missions** ([reports](after/), [order and times](progress.txt), [sources](after/revision.txt)):

| Simulator | Map | Before | With the setting |
|---|---|---|---|
| PyBullet | flat, `nav_obstacle` | 5 of 6 | 5 of 6 |
| PyBullet | 15° hills | 1 of 6 | 5 of 6 |
| MuJoCo | 15° and 25° hills | 5 of 6 | 6 of 6 |
| Isaac | 15° and 25° hills | 6 of 6 | 6 of 6 |
| **Total** | | **17 of 24** | **22 of 24** |

The G1 stayed upright in all 24 (largest tilt 11°) and stopped within 0.82 s. The gain is on the PyBullet hills. One
mission more or less, as on MuJoCo, can be chance.

The two failures, both on PyBullet:

- **Hills, seed 2, run 2:** goal A ends 0.27 m from truth, while the robot's own estimate says 0.07 m. The step back
  cannot see that error; it was 0.17–0.18 m at this goal before the round.
- **Flat, seed 2, run 1:** the robot stops 0.31 m before goal B, beside the block, with "collision ahead", and the goal is
  given up. It had not reached the goal yet, so it was not stepping back. The second run of the same goals passes.

**Verdict.** More missions pass in total and no simulator passes fewer, so the G1 keeps the setting. It is off for every
other robot.
