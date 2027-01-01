# Walking robots stop on Isaac's hills: the terrain had no friction of its own

**Status: adopted for every robot on Isaac. 16 of 18 hill missions pass, 12 before.** The B2 lost one mission in the
round; its three repeats all pass with the new friction.

## The fault

On Isaac the A1 stands still, legs moving, on a 19-20 degree stretch of `generated_hills_legged` near (-1.45, 2.2),
while it climbs 12-16 degrees normally (`following_isaac.txt`, from the recorded missions). The commanded speed is
not the cause: it stops there at 0.4 m/s as well as at 0.3 m/s.

Every generated terrain declares friction 1. Gazebo reads the declaration and MuJoCo's own default is also 1. The
Isaac runtime builds the terrain mesh without a physics material, so the declared value is lost and PhysX uses its own default, presumably
0.5 (the ramp probe below measures it).

`friction_probe.py` walks the four installed policies in MuJoCo with holding contacts at 0.4 m/s and lowers the
friction (`friction_probe.txt`, speeds in m/s for headings -30, 0 and 30 degrees to the slope):

| Robot | Friction 0.5 | Friction 0.75 |
|---|---|---|
| A1, 20 degrees | 0.18 / 0.01 / 0.03 | 0.31-0.34 |
| B2, 20 degrees | 0.02-0.04 | 0.22-0.24 |
| Go2, 20 degrees | -0.11 to 0.16 | 0.23-0.31 |
| G1, 18 degrees | falls in some headings | 0.32 / fell / 0.32 |

At 0.5 all four lose the slope the map allows. This is MuJoCo standing in for PhysX, so it supports the cause but does
not prove it; the round does.

PyBullet has a related gap that this round does not touch: a declared friction of 1 or more leaves the terrain at Bullet's
default 0.5 (`pybullet_spawner.py`, a guard against grounds that declare 100). The walking policies, added to PyBullet
later that day, are not affected: their plant sets friction 1 on the robot and on such terrain (`JointPDPlant.grip`), and the A1 climbs
10-15 degrees at 0.26 m/s for a command of 0.4 m/s (`following.py` on that round's recordings). Wheeled robots on hill terrain keep 0.5.

## The change

`terrain_friction.patch` gives a heightmap mesh the friction its world declares (at most 1) on Isaac. The combine mode
stays at PhysX's `average`, because a track belt's own material must keep outranking the terrain. Against a foot
without a material the pair is then expected at 0.75, not 1. A robot with its own ground material (the B2) now gets
it on terrain as well as on flat ground. Meshes that are not terrain are unchanged.

## The round and its rules, fixed before it ran

`run_all.sh`: 18 missions on Isaac at fixed goals (`cells.txt`: A1 and G1 on both hill maps, B2 and Go2 on
`generated_hills_legged`), first with the installed runtime, then with the patch. `ramp_probe.py` runs in Isaac before
each half: boxes without a material on ramps of 18-46 degrees, with and without a declared friction.

1. A mission passes when the script passes, both goals are within 0.25 m of the true position and the stop takes less than 1.0 s.
2. The change stays if more missions pass in total and no robot passes fewer.
3. If one robot passes fewer, its lost missions run three times with each setting, and that decides for it.
4. Every run counts. The round is invalid if the navigation settings differ between the halves (`revision.txt`), or if the
   ramp with declared friction does not hold a steeper box after the patch than before.

## Results

January 1, 2027, 18 missions per half, one run each:

| Robot | Missions | Before | After |
|---|---|---|---|
| A1 | 6 | 2 | 5 |
| G1 | 6 | 4 | 6 |
| Go2 | 3 | 3 | 3 |
| B2 | 3 | 3 | **2** |
| **Total** | **18** | **12** | **16** |

The ramp check is valid. On a ramp that declares friction 1 the box held up to 25° and slid from 28° before the patch;
after it, it holds up to 35° and slides from 38°. That puts the pair's friction between 0.70 and 0.78, as expected.

No mission that failed before by more than 0.3 m does so now: the A1's seed 1 went from 1.00 m to 0.13 m and the G1's
seeds 2 and 3 from 0.99 m and 0.59 m to 0.09 m and 0.23 m. The G1's seed 2 had fallen over on the way
to the second goal before the patch; no robot fell after it. The A1's remaining miss (seed 2, 0.312 m) is the
[sideways miss at the goal](../r12-sidestep-2027-01-01/README.md), which friction does not change.

The B2 lost seed 2: it stopped 0.27 m from the first goal, against 0.08 m before. By rule 3
[run_repeats.sh](run_repeats.sh) drives that goal three times with each setting.

### Repeats of the B2's seed 2

Three runs with each setting on January 1, 2027 ([reports](reports/repeats/)): 3 of 3 pass with the declared friction,
1 of 3 with the old one. Of its two misses one was 0.251 m and 0.253 m, just over the limit, and the other 0.31 m at the
first goal. The new setting does not pass fewer, so by rule 3 the B2 keeps it. The loss in the round was scatter from
run to run.

**Decision:** terrain on Isaac has the friction its world declares, for every robot.
