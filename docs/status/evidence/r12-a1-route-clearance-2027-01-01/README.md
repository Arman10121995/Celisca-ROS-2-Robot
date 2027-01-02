# More room beside obstacles for the A1's routes (January 1, 2027)

**Status: done January 2, 2027. The A1 keeps the wider clearance: 22 of 22 missions pass, 21 without it.**

## What goes wrong

Nav2's path follower stops when the robot's outline, moved ahead along the commanded arc, would touch an obstacle
("collision ahead"). After a few such stops the goal is given up. In the A1 missions recorded since December 31,
4 of the 6 that gave a goal up had these stops, both of its misses in the [latest MuJoCo hill
round](../r12-heightfield-feet-2027-01-01/README.md#rule-2-missions) among them.
The one miss of the [sidestep round](../r12-sidestep-2027-01-01/README.md#results) on January 2 had them too; its outline passed a block at 0.10 m.

[clearance.py](clearance.py) measures how close the outline comes to an occupied map cell on the way to goal B, by the
simulator's true pose. In 15 hill missions (MuJoCo twice at six goal pairs, Isaac at three) it is 0.00 to 0.28 m. Six
of the 15 come within 0.14 m.

The Go2 had the same fault in October. Its routes were kept away from blocks with an inflation radius of 0.7 m and a cost
scaling of 2.0 in the global costmap. The A1 is 0.60 m long, nearly as long as the Go2, and still has 0.45 m and the default
scaling of 3.0. Beyond 0.45 m from an obstacle a route costs nothing extra, and the A1's corners reach 0.34 m.

## Change

[clearance.patch](clearance.patch) gives the A1 the Go2's two values in the global costmap. The local costmap, which the stop itself
uses, stays as it is, so the stop is no less careful than before.

## Rules, fixed before the results

1. The same 22 goal pairs ([cells.txt](cells.txt)) run with both settings: 11 on MuJoCo, 8 on Isaac, 3 on PyBullet. The goals of the
   15° map and of `nav_obstacle` are those of the [A1 policy round](../r12-a1-hill-missions-2027-01-01/README.md), those of the 25° map
   come from the latest MuJoCo round.
2. A mission passes only strictly: the script passes, both goals within 0.25 m of the true pose, standing within 1.0 s of Stop.
3. The A1 gets the wider clearance if more of its missions pass in total and no simulator passes fewer. If the totals and every simulator are
   equal, it gets it if fewer missions have a "collision ahead" stop. Otherwise it keeps its setting.
4. Every run counts; none is repeated for its result.
5. The round starts only after the A1's policy and sidestep rounds are complete and their verdicts are committed, because both may change its
   settings. Both halves then use the same settings.

Added before the run: the [round on the PyBullet motor law](../r12-pybullet-pd-law-2027-01-02/README.md) comes first. Both settings
here use the law it chooses.

## Results

All 44 missions ran once. The reports are in [missions](missions).

| Simulator | 0.45 m, scaling 3.0 | 0.7 m, scaling 2.0 |
|---|---|---|
| MuJoCo | 10 of 11 | 11 of 11 |
| Isaac | 8 of 8 | 8 of 8 |
| PyBullet | 3 of 3 | 3 of 3 |
| **All** | **21 of 22** | **22 of 22** |

Rule 3 gives the A1 the wider clearance: more missions pass and no simulator passes fewer. The mission it gained is pair 3 of the
15° map on MuJoCo. There the earlier setting gave goal B up after 29 "collision ahead" messages, with the outline at a block.

The gain rests on one mission, and it does not show that the routes now stay further away:

- The outline comes within 0.10 m of an obstacle in 11 of 18 hill missions, against 10 before.
- The stops did not disappear. At pair 3 the wider setting had 9 such messages on MuJoCo and 4 on PyBullet, where the earlier one
  had none, and the robot went on each time.

Goal B of pair 3 lies 0.30 m from a block, nearer than the A1's corners reach (0.34 m). No route clearance can avoid the
block there; the robot has to arrive at a suitable angle.
