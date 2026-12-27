# R9.3: support matrix, December 26

The [matrix](support-matrix-current.md) now covers **524 cells** (robot, map,
simulator and task) from 1,460 evidence records. The December 8 matrix had
386 cells from 914 records.

| Result | Cells | Meaning |
|---|---|---|
| Passed | 491 | Every run of the newest round passed |
| Mixed | 16 | Some runs of the newest round passed |
| Failed | 16 | No run of the newest round passed |
| Not tested | 1 | Only a bounded start-up report exists |

These counts include the repeats up to December 27. The tables below describe
the first version of this matrix, with 1,376 records. Later results are in the
[repeat of failing cells](../v13-failing-cells-2026-12-26/README.md).

A passed cell is a short simulator screen. It does not qualify the robot for
that task in general. Combinations that are not listed are untested.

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
- **The limits are unchanged.** A navigation pass needs every goal within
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

## Cells that do not pass

**Flat ground, measured in December**

| Robot | Map | Simulator | Runs passed | Cause |
|---|---|---|---|---|
| Husky | `nav_obstacle` | Gazebo | 0/3 | Goal errors of 0.35 to 0.51 m; fix not measured yet |
| Husky | `nav_obstacle` | PyBullet, Isaac | 2/3 each | One aborted goal each; fix not measured yet |
| TIAGo | `nav_obstacle` | MuJoCo, Isaac | 0/3 each | Aborted goals; MuJoCo passes 3/3 since December 27, Isaac open |
| TIAGo | `nav_obstacle` | PyBullet | 1/3 | Aborted goals; fix not measured yet |
| TurtleBot3 Waffle | `nav_obstacle` | Gazebo | 0/1 | One goal error of 0.257 m |
| B2 | `nav_obstacle` | Isaac | 2/3 | One goal error of 0.346 m |
| Go2, `walk_r3` | `nav_obstacle` | MuJoCo | 2/3 | One stop took 1.74 s |
| Go2, `walk_r3` | `nav_obstacle` | Isaac | 0/3 | Two missions failed; one goal error of 0.251 m |
| Bumperbot | `simple_office` | Gazebo | 2/3 | Localization drifts in a room with few features (December 1) |
| ANYmal, `walk_r2` | `nav_empty` | Isaac | 0/1 | Still moving at 0.06 m/s in the stop phase; limit 0.05 |

**Generated terrain (December 25)**

| Robot | Map | Simulator | Runs passed |
|---|---|---|---|
| Go2 | `generated_hills_legged` (15°) | Gazebo | 7/8 |
| Go2 | `generated_hills` (25°) | Gazebo | 2/3 |
| A1 | `generated_hills_legged` | Isaac, MuJoCo | 0/3 each |
| A1 | `generated_hills` | MuJoCo | 1/3 |
| G1 | `generated_hills_legged` | Isaac | 1/3 |
| G1 | `generated_hills_legged` | MuJoCo | 2/3 |
| G1 | `generated_hills` | MuJoCo | 2/3 |
| B2 | `generated_hills_legged` | MuJoCo | 1/3 |
| B2 | `generated_hills_legged` | Isaac | 0/3 |

**Older results that have not been repeated**

- **Go2 trained policies:** `walk_r1` and `walk_r2` navigation and `rough_r1`
  drive.
- **G1 `walk_r1`:** the MuJoCo drive.
- **Cars:** four-wheel steering on Isaac (October 5), and rear steering
  in the MuJoCo warehouse (December 7). An earlier version of this page also
  listed rear steering on the Gazebo course and anti-Ackermann on the Isaac
  course as not repeated. They had passed on November 15; that round had not
  been indexed.
- **Oomwoo:** the CELISCA room mission on Gazebo.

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
- **Reports the indexer cannot read:** pick-and-place and hand rounds, stairs
  and get-up rounds, BlueROV2, and the walking-gait and policy screens.
  Their receipts are in the [ledger](../../platform-status.yaml).

## Regenerate

```bash
python3 scripts/r9_3_support_matrix.py --out-directory docs/status/evidence/support-matrix-2026-12-26
```

Add new reports first, with `scripts/r9_3_index_missions.py <batch.yaml>`.
