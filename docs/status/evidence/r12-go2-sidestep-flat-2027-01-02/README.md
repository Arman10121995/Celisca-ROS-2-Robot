# Go2 on flat ground with the sidestep (2027-01-02)

The Go2's sidestep (`sidestep_speed: 0.3`) was adopted after
[hill missions only](../r12-sidestep-2027-01-01/README.md). Its missions on
`nav_obstacle`, and its PyBullet missions on the 15° hills, were run before
that. This round repeats them with the sidestep.

## Missions

`cells.txt` lists 23 missions (`simulator map seed goal A goal B`). All goals
were used before:

| Missions | Goals from | Result without the sidestep |
| --- | --- | --- |
| `nav_obstacle`: 11 Gazebo, 3 MuJoCo, 3 Isaac | [goal stop round](../v13-go2-flat-goal-stop-2027-01-01/README.md), "after" | 16 of 17 (Gazebo 10 of 11) |
| PyBullet: 3 `nav_obstacle`, 3 `generated_hills_legged` | [clock round](../r12-pybullet-clock-2027-01-01/README.md) | 5 of 6 (`nav_obstacle` seed 2 ended 0.254 m from goal B) |

`run_all.sh` runs each mission once with the committed settings.

A mission passes if it reaches both goals within 0.25 m of the true position
and stops within 1 s after the cancelled goal.

## Rules, fixed before the run

1. The sidestep stays as it is if the round passes at least as many missions as
   before (21 of 23) and no simulator passes fewer than before.
2. Otherwise every mission that passed before and failed now is run three more
   times with the sidestep and three times without it. If it passes less often
   with the sidestep, the sidestep is limited to the hill maps.
3. All runs count, including those that fail for another reason. A run whose
   simulator did not start is repeated and named here.

Added before the run: the [round on the PyBullet motor law](../r12-pybullet-pd-law-2027-01-02/README.md) comes first. If it changes the law,
the PyBullet missions here differ from their baseline in the sidestep and in the law. The repeats of rule 3, with and
without the sidestep, then use the same law.

## Result

Pending.
