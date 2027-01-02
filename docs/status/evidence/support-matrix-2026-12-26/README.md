# R9.3: support matrix, December 26

The [matrix](support-matrix-current.md) now covers **686 cells** (robot, map,
simulator and task) from 2,267 evidence records. The December 8 matrix had
386 cells from 914 records.

| Result | Cells | Meaning |
|---|---|---|
| Passed | 659 | Every run of the newest round passed |
| Mixed | 6 | Some runs of the newest round passed |
| Failed | 20 | No run of the newest round passed |
| Not tested | 1 | Only a bounded start-up report exists |

These counts include the repeats up to January 2. The tables below describe
the first version of this matrix, with 1,376 records. Later results are in the
[repeat of failing cells](../v13-failing-cells-2026-12-26/README.md).

A passed cell is a short simulator screen. It does not qualify the robot for
that task in general. Combinations that are not listed are untested.

## Changes on January 2

[Mobile Fetch](../r36-local-arm-bench-2026-12-27/mobile-mujoco-20270102/README.md)
adds four MuJoCo cells. Localization, SLAM and 3D SLAM passed in nav_empty.
The first navigation mission failed in nav_obstacle.

75 reports were added: the [corrected MuJoCo hills](../r12-heightfield-feet-2027-01-01/README.md) (26), the G1 on PyBullet at
[1000 Hz](../r12-pybullet-g1-rate-2027-01-01/README.md#results) (12) and the
[sidestep to the goal](../r12-sidestep-2027-01-01/README.md#results) of the Go2 and the A1 (37). Six cells changed.

| Robot | Map and simulator | Before | Now |
|---|---|---|---|
| Go2 | `generated_hills_legged`, Gazebo | 5/8 | 8/8 |
| A1 | `generated_hills_legged`, MuJoCo | 2/3 | 3/3 |
| A1 | `generated_hills_legged`, Isaac | 2/3 | 3/3 |
| A1 | `generated_hills`, MuJoCo | 3/3 | 2/3 |
| G1 | `nav_obstacle`, PyBullet | 0/3 | 5/6 |
| G1 | `generated_hills_legged`, PyBullet | 0/3 | 1/6 |

Later that day the 24 missions of the G1 with the [step back to its goal](../r12-g1-goal-hold-2027-01-01/README.md#results)
were added. `generated_hills_legged` on PyBullet rises from 1/6 to 5/6 and `generated_hills` on MuJoCo from 2/3 to 3/3;
its other four cells keep their result.

24 PyBullet missions of the four walking robots followed, the half of the
[motor-law round](../r12-pybullet-pd-law-2027-01-02/README.md#results) that ran with the installed law. Each cell has three
new runs, and four cells change from mixed to passed: A1 and G1 on `generated_hills_legged`, Go2 and G1 on
`nav_obstacle`. The B2 stays at 1/3 on the hills. The G1's two cells passed 5/6 each in the round before, with the same
settings, so its true rate is probably below 100 %.

24 missions of the B2 at its [kept walking speed](../r12-b2-walking-speed-2027-01-02/README.md#results) were added last, 23
of them passed. On `generated_hills_legged` Isaac rises from 2/3 to 6/6, PyBullet from 1/3 to 5/6, and MuJoCo passes 6/6. All
six runs on `nav_obstacle` passed.

The 22 missions of the A1 with its [wider route clearance](../r12-a1-route-clearance-2027-01-01/README.md#results) followed.
All passed, so `generated_hills` on MuJoCo rises from 2/3 to 3/3. Its other seven cells stay passed.

The Go2's [23 repeats on flat ground and hills](../r12-go2-sidestep-flat-2027-01-02/README.md#results) were added after that.
`generated_hills_legged` on PyBullet falls from 3/3 to 2/3: one run ended 0.268 m from its goal. The other four cells
keep their result.

## Changes on January 1

The [22 doorway attempts](../r59-loaded-passage-2026-12-29/README.md#january-1-evidence-reconciliation)
update five existing cells. Each newest round passed once. Only six of the
22 attempts across revisions delivered. The previous 0/3 rows below refer
to the December 27 baseline. No laser-assisted TIAGo results are included.

55 hill missions of the four walking robots were added. They use the settings
adopted this week: contacts that hold the feet on MuJoCo, walking on to the
closest approach at a goal, and the declared ground friction on Isaac.

| Robot | Map and simulator | Before | Now |
|---|---|---|---|
| A1 | `generated_hills`, MuJoCo | 0/3 | 3/3 |
| A1 | `generated_hills_legged`, MuJoCo | 0/3 | 2/3 |
| A1 | `generated_hills_legged`, Isaac | 1/3 | 2/3 |
| B2 | `generated_hills_legged`, MuJoCo | 1/3 | 3/3 |
| B2 | `generated_hills_legged`, Isaac | 1/3 | 2/3 |
| Go2 | `generated_hills`, Gazebo | 2/3 | 3/3 |
| Go2 | `generated_hills_legged`, MuJoCo | 3/8 | 8/8 |
| Go2 | `generated_hills_legged`, Gazebo | 7/8 | 5/8 |
| G1 | `generated_hills_legged`, Isaac | 1/3 | 3/3 |
| G1 | `generated_hills_legged`, MuJoCo | 2/3 | 3/3 |

The G1 on `generated_hills` in MuJoCo stays at 2/3, and the Go2 on Gazebo got worse.
Cells with fewer than all runs passed stay mixed.

Oomwoo's two rooms in the CELISCA lab on Gazebo change from failed to passed. Its
[round of December 31](../repeats-2026-12-29/README.md#december-31-bounded-recovery-round)
docked 3 of 3 and had not been indexed. An earlier round that day docked 2 of 3, before the robot was allowed more
recoveries.

Eight cells are new: the four walking robots on PyBullet
([24 missions](../r12-pybullet-clock-2027-01-01/README.md#results)).

| Robot | `nav_obstacle` | `generated_hills_legged` |
|---|---|---|
| Go2 | 2/3 | 3/3 |
| A1 | 3/3 | 2/3 |
| B2 | 3/3 | 1/3 |
| G1 | 0/3 | 0/3 |

## Changes on December 31

46 reports from December 27 to 30 were added. No new cell appeared, and six
existing cells changed.

| Robot | Map and simulator | Before | Now |
|---|---|---|---|
| PR2 | `nav_obstacle`, Isaac | 2/3 | 3/3 |
| B2 | `nav_obstacle`, MuJoCo | 0/1 | 1/1 |
| B2 | `generated_hills_legged`, MuJoCo | 0/3 | 1/3 |
| B2 | `generated_hills_legged`, Isaac | 2/3 | 1/3 |
| Go2 | `nav_obstacle`, Gazebo | 1/1 | 0/1 |
| Go2 | `generated_hills_legged`, MuJoCo | 3/3 | 3/8 |

The Go2 and B2 drove with their deployed policies. Because only the newest round
counts, the single B2 runs of December 28 on `nav_obstacle` hide the longer
round of the day before, which passed 8 of 12.

19 more reports from December 27 were added later the same day. TIAGo on
`nav_obstacle` in Isaac changed from 0/3 to 3/3 with the path-following
controller. EVE in Isaac was measured again and still fails its drive check and
its three missions.

The B2 on `nav_obstacle` in Isaac changed from 0/1 to 6/6 after a repeat on
December 31, in which it plans forward curves for its whole body.

Eleven missions of the deployed A1 policy were added in the evening. The A1 on
`generated_hills` in MuJoCo changed from 1/3 to 0/3 at the same goals, so that cell
now counts as failed. See the [A1 r3 round](../r12-slope-training-2026-12-26/README.md#a1-r3-on-the-hill-missions-december-31).

The 13 `simple_office` missions of December 28 were added too. Bumperbot changed
from 5/6 to 6/6 on Gazebo and from 0/1 to 3/3 on Isaac. The map now has the panels
inside the table.

Four PR2 reports on MuJoCo with the corrected casters followed. The PR2's cells
stay passed.

EVE in Isaac passes since the evening of December 31: the drive check changed from
0/1 to 1/1 and `nav_obstacle` from 0/3 to 3/3, with physics at 240 Hz.

## What changed in the counting

- **Whole rounds count.** A cell used to show its last indexed run only. It
  now shows every run of the newest round, so a 1/3 result can no longer
  appear as a pass. Counted this way, the December 8 records give 368 passed,
  4 mixed, 13 failed and 1 not tested.
- **The newest round replaces older ones, even when it is shorter.** Some
  cells that passed 3/3 earlier now show a later one-run regression check. The
  "Newest round" column gives the number of runs.
- **Dates decide which round is newest.** Previously the record added last
  won, so an old round indexed late would have hidden a newer one. Records of
  the same date still go by index order.
- **Drive checks have an upper speed limit** since December 27. A robot that
  moves faster than 1.5 times the commanded speed fails. Before, only half the
  speed was required, so EVE sliding across the floor on Isaac would have
  passed. No existing cell changed.
- **The other limits are unchanged.** A navigation pass needs every goal within
  0.25 m by simulator truth and a stop within 1.0 s. The legged and Stretch
  missions accept 0.30 m, so their own READMEs can report a pass that this
  matrix does not.

## New records

[mission-batch.yaml](mission-batch.yaml) lists the 230 added reports in 117
groups. They cover the source-mass rounds on PyBullet, MuJoCo and Isaac, the
Stretch 3, the Go2 and ANYmal walking policies, legged navigation over
generated terrain, MOLAR HRI in CELISCA and the clean-container missions.

[missed-rounds-batch.yaml](missed-rounds-batch.yaml) adds 102 reports from
November 12 to December 6 that were measured but never indexed:

- **Bumperbot on seven more maps**, on all four simulators: the warehouse,
  house, office, two warehouse demos, the residential demo and the map with
  walking people. These are 28 of the 29 new cells.
- **The November 15 car course**, which passed 13/13. It replaces the
  November 5 failures of the rear-steer car on Gazebo and the anti-Ackermann
  car on Isaac.
- **Vacuum jobs from November 28**, one myAGV Pro mission on PyBullet (the
  other new cell), and the December 6 goal-latching runs.

Tuning variants, diagnosis runs and trials from those rounds stay out.

[failing-cells-batch.yaml](../v13-failing-cells-2026-12-26/failing-cells-batch.yaml)
adds 130 reports from the [repeat of failing cells](../v13-failing-cells-2026-12-26/README.md).
They give 56 new cells: 22 drives and command-loss stops, and 34
`nav_obstacle` missions of nine wheeled robots. Five cells that did not pass
before now pass: the B2 on MuJoCo, the A1 on Isaac, the Stretch 3 on PyBullet,
and Bumperbot's camera calibration on Gazebo and Isaac.

Four drives in [drives/](drives/) were measured for this matrix. The earlier
screen commanded 0.4 m/s, which is above these robots' configured limits, so
they could not reach half of it. `sim_drive_check.py --speed-scale 0.45`
commands 0.18 m/s instead. The pass rule is the same.

| Robot | Simulator | Limit (m/s) | Measured (m/s) |
|---|---|---|---|
| TurtleBot3 Burger | MuJoCo | 0.18 | 0.180 |
| TurtleBot3 Waffle | MuJoCo | 0.18 | 0.179 |
| Stretch 3 | PyBullet | 0.20 | 0.180 |
| Stretch 3 | Isaac | 0.20 | 0.177 |

Each is one run, and each robot came to rest afterwards.

## Arms, mobile fetches and walking gaits

[arm-fetch-gait-batch.yaml](arm-fetch-gait-batch.yaml) adds 254 reports measured
between December 19 and January 1. The indexer could not read them before. They
give 137 cells. No simulation was run for this.

| Task | Judged by | Cells passed |
|---|---|---|
| `pick_place_repeat` | Ten moves of one object in a row, each within 1 cm and 5° of its plan | 58 of 60 |
| `camera_pick_place_repeat` | Ten pairs of moves, one from the wrist camera and one from simulator truth; same limits | 31 of 32 |
| `mobile_fetch`, also with `_rgbd` and `_nav2` | One fetch from table to table; the block rests within 3 cm | 22 of 25 |
| `gait_terrain` | Forward and both turns over relief, each at least half the commanded motion | 15 of 20 |

`_rgbd` means that the camera measured the block, `_nav2` that Nav2 drove the carry.
An arm repeat passes only if every move in it passes, so 19 of 20 is a failure.
The errors are computed again from the recorded poses. They agree with the
verdicts of the original scripts.

| Robot | Map | Simulator | Result | Cause |
|---|---|---|---|---|
| Panda with Robotiq 2F-140 | wide box, arch, camera | PyBullet | 6/10, 9/10 and 19/20 moves | Not found; [round](../r57-pybullet-torsion-2026-12-31/README.md) |
| TIAGo | `mobile_fetch_lab_uneven` | MuJoCo, PyBullet, Isaac | 0/1 each | It cannot cross this ground, and now refuses it; [round](../r59-uneven-fetch-2026-12-25/README.md#tiago) |
| Stretch 3 | `mobile_fetch_lab_rooms` | PyBullet, Isaac | 0/3 each | Loaded passage through a doorway; [round](../r59-rooms-rpp-2026-12-27/README.md), [later trials](../r59-loaded-passage-2026-12-29/README.md) |
| TIAGo | `mobile_fetch_lab_rooms` | MuJoCo, PyBullet, Isaac | 0/3 each | The same |
| Centipede | `gait_rough_relief` (40 mm) | all four | 0/1 each | [round](../r106-gait-terrain-2026-12-26/README.md) |
| Centipede | `gait_low_relief` (8 mm) | PyBullet | 0/1 | The same |

Most of these cells have one report per simulator; a fetch or gait cell
can therefore rest on a single run.

Left out: trials of settings that were not kept, the hexapod on 40 mm relief (it
must refuse, which is a safety check and not a walk), fetches from November
in an older report format, and the F100 rounds still in progress.

## Cells that do not pass

The rows below are the December 27 state. The last column says what has changed since.

**Flat ground, measured in December**

| Robot | Map | Simulator | Runs passed | Cause |
|---|---|---|---|---|
| Husky | `nav_obstacle` | Gazebo | 0/6 | Turns about a point 0.2 m behind its centre; 6/6 since January 1, with a small wheel slip |
| TIAGo | `nav_obstacle` | Isaac | 0/3 | Turned much slower than commanded. 3/3 since December 27 with a path-following controller |
| PR2 | `nav_obstacle` | Isaac | 2/3 | Nav2 aborted the last goal 0.108 m away; the casters blocked the base for seconds. 3/3 since, with corrected casters |
| Oomwoo | `celisca_floor_1_furniture` | Gazebo | 0/3 | The robot slips into walls that only hold from one side. Later rounds: [review](../repeats-2026-12-29/README.md) |
| B2 | `nav_obstacle` | MuJoCo | 0/1 | One goal error of 0.318 m; 4/6 with corrected odometry on December 27 |
| B2 | `nav_obstacle` | Isaac | 0/1 | One goal error of 0.570 m; 4/6 with new localization settings. 6/6 since December 31, planning forward curves |
| Go2, `walk_r3` | `nav_obstacle` | MuJoCo | 2/3 | One stop took 1.74 s |
| Go2, `walk_r3` | `nav_obstacle` | Isaac | 0/3 | Two missions failed; one goal error of 0.251 m |
| Bumperbot | `simple_office` | Gazebo | 5/6 | The map lacked the panels inside the table; 6/6 with the corrected map |
| Bumperbot | `simple_office` | Isaac | 0/1 | Same cause; 3/3 with the corrected map |
| EVE R3 | `nav_empty` | Isaac | 0/1 | Fell over: its wheels had taken over the base's zero friction. 1/1 since December 31, with physics at 240 Hz |
| EVE R3 | `nav_obstacle` | Isaac | 0/3 | Same cause; 3/3 since December 31 |
| ANYmal, `walk_r2` | `nav_empty` | Isaac | 2/3 | Still moving at 0.06 m/s in one stop phase; limit 0.05 |

The two B2 rows show the newest round only: one run each, driven on
December 27 to compare its policy with a trained one. The rounds before it
passed 5 of 6 on MuJoCo and 2 of 3 on Isaac.

**Generated terrain (A1 and B2 December 27, others December 25)**

| Robot | Map | Simulator | Runs passed |
|---|---|---|---|
| Go2 | `generated_hills_legged` (15°) | Gazebo | 7/8 |
| Go2 | `generated_hills` (25°) | Gazebo | 2/3 |
| A1 | `generated_hills_legged` | Isaac | 1/3 |
| A1 | `generated_hills_legged` | MuJoCo | 0/3 |
| A1 | `generated_hills` | MuJoCo | 1/3 |
| G1 | `generated_hills_legged` | Isaac | 1/3 |
| G1 | `generated_hills_legged` | MuJoCo | 2/3 |
| G1 | `generated_hills` | MuJoCo | 2/3 |
| B2 | `generated_hills_legged` | MuJoCo | 0/3 |
| B2 | `generated_hills_legged` | Isaac | 2/3 |

The hill missions accept a stop within 0.30 m of the goal; this matrix accepts
0.25 m. Two of the B2's three MuJoCo missions passed the first limit but not
the second, with errors of 0.300 and 0.270 m.

**Older results that have not been repeated**

- **Go2 trained policies:** `walk_r1` and `walk_r2` navigation and `rough_r1`
  drive.
- **G1 `walk_r1`:** the MuJoCo drive.
- **Cars:** four-wheel steering on Isaac (October 5), and rear steering
  in the MuJoCo warehouse (December 7). An earlier version of this page also
  listed rear steering on the Gazebo course and anti-Ackermann on the Isaac
  course as not repeated. They had passed on November 15; that round had not
  been indexed.

## Not in this matrix

- **PyBullet mass round 1, three robots.** `asset_fetch` is display-only. The
  two tracked robots were commanded on `/cmd_vel` instead of `/key_vel`;
  their correct repeats 2 and 3 are included.
- **Terrain runs before December 25's corrected map**, because the map was
  mirrored, and later rounds that tried settings or planners that were not
  kept.
- **Tuning, comparison and diagnosis runs** from the November and December
  rounds: car controller trials, goal-latching variants, floor and map-fix
  trials, loaded-host runs, vacuum diagnosis runs and learned-detector vacuum
  missions. Their own receipts report them.
- **Multi-leg navigation on the relief maps.** One file lists several robots,
  and the newest repeats are summaries: [18 of the 20 acquired maps were
  navigated](../repeats-2026-12-29/README.md).
- **Reports the indexer cannot read:** single picks, hand rounds, stairs
  and get-up rounds, BlueROV2, and the walking-policy screens.
  Their receipts are in the [ledger](../../platform-status.yaml).

## Regenerate

```bash
python3 scripts/r9_3_support_matrix.py --out-directory docs/status/evidence/support-matrix-2026-12-26
```

Add new reports first, with `scripts/r9_3_index_missions.py <batch.yaml>`.
