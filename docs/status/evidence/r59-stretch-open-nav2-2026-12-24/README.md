# Stretch 3 fetch with Nav2 in the open fetch lab (December 24, 2026)

**Result: 3/3 on PyBullet and 3/3 on Isaac.** In Navigation mode the Stretch 3 (URDF) finds the block with
its head camera, picks it, carries it over a Nav2 leg to the drop table, places it and withdraws in
`mobile_fetch_lab`, which has no walls. Status: implemented, experimental.

On [December 19](../r59-stretch-grasp-2026-12-19/README.md) two PyBullet attempts here failed on the first leg:
AMCL was 0.31 and 0.35 m off, and Nav2 refused to plan from inside a table's inflation.

## The change

513 of the 640 lidar beams return nothing in this map, so AMCL has only two tables to match. The new overlay
[`mobile_fetch_lab.yaml`](../../../../src/robot_lab_localization/config/robots/asset_hello_stretch3/mobile_fetch_lab.yaml)
applies to this robot on this map only. It selects AMCL's beam model (first hit along each ray, so a pose
inside a table does not fit the scan), 160 beams, and updates every 0.04 m or 0.05 rad. The map, the task, the
tolerances and the walled lab's settings are unchanged. The parts of the overlay were not tested separately.

## Runs

Each run also passed both interlock probes and the withdrawal check.

| Run | AMCL error, empty leg | AMCL error, loaded leg | End of loaded leg | Block from plan | Task time |
|---|---|---|---|---|---|
| `pybullet-1` | 52 mm | 14 mm | handed over | 5.8 mm | 139 s |
| `pybullet-2` | 44 mm | 43 mm | handed over | 0.2 mm | 139 s |
| `pybullet-3` | 43 mm | 27 mm | handed over | 2.4 mm | 142 s |
| `isaac-1` | 22 mm | 49 mm | Nav2 arrived | 5.4 mm | 169 s |
| `isaac-2` | 11 mm | 35 mm | Nav2 arrived | 5.2 mm | 164 s |
| `isaac-3` | 12 mm | 28 mm | Nav2 arrived | 4.1 mm | 165 s |

- AMCL error is measured against the simulator's pose once the base has stopped at the end of the leg.
- "Handed over" means the task cancelled the Nav2 goal near its end and started docking; "Nav2 arrived" means
  Nav2 reported the goal reached. Both are accepted endings. Nav2 leaves the base 0.12-0.17 m from its goal.
- "Block from plan" is the horizontal distance from the released block to the planned (0.45, 2.05).

## Limits

- The last stretch to each table (docking) and the withdrawal steer by the simulator's pose, not by AMCL.
- One start pose, one block and one route were tested.
- The runs used the working tree above `521451db`, which included another agent's uncommitted edits to
  `urdf_pick_place.py`.

`run_all.sh` repeats the runs and `table.py` prints the figures.
