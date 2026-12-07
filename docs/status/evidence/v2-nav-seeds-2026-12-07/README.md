# V2: the navigation matrix with seeds 2 and 3 (December 7, 2026)

**Status: measured. Bumperbot and Labbot passed all 32 cells: four
backends × two maps × two robots × seeds 2 and 3.**

## Protocol

The [November 21 matrix](../v2-nav-matrix-2026-11-21/README.md) with the
seed changed:

- **Launch.** `scripts/sim_nav_mission.sh <sim> <robot> <map> <out>` launches
  `mode:=nav`.
- **Mission.** `sim_nav_mission.py --seed N` picks seeded goals:
  - goal A, a detour around an obstacle;
  - cancel one second in;
  - resume;
  - goal B, near an obstacle.
- **Judged by truth.** Position within 0.30 m and heading within 15°.
  November used seed 1.
- **Cells.** Gazebo, MuJoCo, PyBullet and Isaac; `nav_obstacle` and
  `nav_maze`; Bumperbot and Labbot; seeds 2 and 3. One lock hold per run
  (`run_round.sh`).

## Results

| Backend | Bumperbot nav_obstacle | Bumperbot nav_maze | Labbot nav_obstacle | Labbot nav_maze |
|---|---|---|---|---|
| Gazebo | 2/2 | 2/2 | 2/2 | 2/2 |
| MuJoCo | 2/2 | 2/2 | 2/2 | 2/2 |
| PyBullet | 2/2 | 2/2 | 2/2 | 2/2 |
| Isaac | 2/2 | 2/2 | 2/2 | 2/2 |

With November's seed 1 (16/16), every cell has now passed three seeds.

## Index and matrix

- **Index.** `mission-batch.yaml` added the 32 reports to the runtime
  evidence index with `scripts/r9_3_index_missions.py`, which now holds 820
  records. The source hashes are at revision `44c68068`, the installed build
  the round ran.
- **Matrix.** It was regenerated in
  [support-matrix-2026-12-07](../support-matrix-2026-12-07/README.md): 354
  measured cells, unchanged because these cells were measured before.

## Limits

- **Scope.** One run per seed, two maps, and the diff-drive robots only.

## Files

- `runs/<sim>_<robot>_seed<N>_<map>.json`: one report per cell.
- `runtime-sha256.txt`: hashes of the launch logs and traces in
  `robot_lab_runtime/v2-nav-seeds-20261207`, without the TF bag databases.
