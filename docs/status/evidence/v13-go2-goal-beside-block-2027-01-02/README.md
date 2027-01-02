# Turn before the last step to a goal beside a block (2027-01-02)

The Go2 missed one flat goal in every round on Gazebo: goal B (-8.225, -3.125)
on `nav_obstacle`, 0.30 m from the long side of a block. Its footprint reaches
0.36 m to the front, 0.33 m to the back and 0.18 m to the sides, so it fits at
this goal only when it stands within about 17 degrees of the block's
direction. It arrives facing the block, and the controller stops it 0.30 m
before the goal with "collision ahead".

## Change

`goal_step.patch` changes the controller of all walking robots
(`goal_latching_rpp.cpp`). It acts only when the earlier logic reports an
error such as "collision ahead", less than 0.35 m from the goal, and only for
robots that turn on the spot and have a `sidestep_speed` (Go2 and A1). Then:

1. It looks for the smallest turn after which the footprint can move straight
   to the goal without touching an obstacle of the local costmap. It turns
   10 degrees further than the first heading that fits, and it never turns
   through a heading that does not fit.
2. The robot turns on the spot to this heading.
3. It walks straight to the goal, sideways if needed.

If no heading fits, the earlier error is reported as before.

## Missions

`cells.txt` lists them (`kind robot simulator number goal A goal B`).

| Kind | Robot, simulator | Goals | Runs |
| --- | --- | --- | --- |
| beside | Go2, Gazebo | the known goal twice, 6 new goals | before and after |
| beside | Go2, MuJoCo | the same 6 new goals | before and after |
| beside | A1, MuJoCo | the first 3 of them | before and after |
| ordinary | Go2, Gazebo (4) and MuJoCo (2) | goals passed in [the last flat round](../r12-go2-sidestep-flat-2027-01-02/README.md) | after |

`pick_goals.py` chose the new goals at random (seed 102) before any run: 0.30 m
beside a straight edge, at least 2.5 m apart, where the robot does not fit
facing the edge. Goal A lies 2 m straight out, so the robot arrives facing it.

`run_all.sh` runs everything. `judge.py RUN_FOLDER` counts the results. A
mission passes if it reaches both goals within 0.25 m of the true position
and stops within 1 s after the cancelled goal. The judge also measures the
room between the robot's outline and the blocks on the map.

## Rules, fixed before the run

1. The change is kept if the "beside" missions pass at least three times more
   often after it than before, out of 17, no group of `judge.py` passes fewer
   than before, and all 6 ordinary missions pass.
2. If "before" passes 15 or more of 17, these goals do not show the fault, and
   rule 1 cannot be met. The change is then kept only if the known goal passes
   both times after it and failed at least once before it, with the other two
   conditions of rule 1.
3. In every mission that passes with the change, the outline keeps at least
   0.04 m of room (the least room of a passed mission in the last flat round
   was 0.071 m). Otherwise the change is not kept.
4. Every run counts. Only a run whose simulator did not start is repeated, and
   it is named here.
5. If the change is not kept, `git apply -R` removes it and the package is
   built again.

## Results

Pending.
