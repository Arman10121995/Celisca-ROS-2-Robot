# V2: Bumperbot SLAM and 3D SLAM on four backends (December 7, 2026)

**Status: measured. Bumperbot mapped `nav_obstacle` and `nav_maze` with
slam_toolbox on Gazebo, MuJoCo, PyBullet and Isaac (8/8 routes completed).
It mapped `nav_obstacle` with RTAB-Map 3D SLAM on MuJoCo and Gazebo (2/2).
Every map's occupied cells lie at walls: precision 0.93–1.00.**

## Protocol

`scripts/slam_mapping_check.sh <sim> bumperbot <map> <out.json>` launches
`mode:=slam`. `slam_mapping_check.py` then drives the robot along an A*
route through the world's reference map. Only the drive harness reads truth;
SLAM sees the robot's own scan and odometry.

**Routes.**
- `nav_obstacle` uses the standard loop through (−3.2, −3.8) and
  (3.3, −3.4) and back, 26.9 m.
- `nav_maze` goes via (8, 8) and (−8, 8) and back, 66.7 m.
- 3D SLAM uses the `nav_obstacle` loop with `mode:=3d_slam` (RTAB-Map with
  the RGB-D camera). The trailing launch argument overrides the checker's
  `mode:=slam`.

**Scores**, against truth after aligning the frames at the start:
- **trajectory:** the RMSE of the SLAM pose;
- **precision:** the share of SLAM occupied cells within 0.10 m of a
  reference wall;
- **recall:** the share of reference wall surface within 3 m of the path
  that the SLAM map covers within 0.10 m.

## Results

| Mode | Map | Backend | Route | Trajectory RMSE (max) | Precision | Recall | Mean wall distance |
|---|---|---|---|---|---|---|---|
| 2D | nav_obstacle | Gazebo | 25.3 m | 0.061 m (0.090) | 0.928 | 0.651 | 0.137 m |
| 2D | nav_obstacle | MuJoCo | 25.3 m | 0.014 m (0.026) | 1.000 | 0.712 | 0.052 m |
| 2D | nav_obstacle | PyBullet | 25.7 m | 0.016 m (0.034) | 1.000 | 0.721 | 0.054 m |
| 2D | nav_obstacle | Isaac | 25.3 m | 0.013 m (0.033) | 1.000 | 0.562 | 0.059 m |
| 2D | nav_maze | Gazebo | 64.4 m | 0.047 m (0.121) | 0.982 | 0.544 | 0.075 m |
| 2D | nav_maze | MuJoCo | 64.3 m | 0.035 m (0.062) | 1.000 | 0.470 | 0.058 m |
| 2D | nav_maze | PyBullet | 65.0 m | 0.023 m (0.048) | 1.000 | 0.431 | 0.067 m |
| 2D | nav_maze | Isaac | 64.3 m | 0.055 m (0.108) | 1.000 | 0.493 | 0.060 m |
| 3D | nav_obstacle | MuJoCo | 25.3 m | 0.035 m (0.066) | 1.000 | 0.548 | 0.059 m |
| 3D | nav_obstacle | Gazebo | 25.3 m | 0.032 m (0.053) | 1.000 | 0.563 | 0.057 m |

- **Gazebo.** Its noisy lidar and wheel odometry give the largest
  trajectory error on `nav_obstacle` and the only stray cells (precision
  0.93).
- **Recall.** It is below 1 on every backend. It counts wall surface
  within 3 m of the path, including walls behind obstacles that the scan
  never sees.
- **3D grids.** The RTAB-Map grids are sparser (about 1,330 occupied cells
  against 2,000–3,500) and cover about 0.55 of the nearby walls.

## A checker fix

The first maze runs crashed in `slam_mapping_check.py`
(`maze-indexerror/` in the runtime folder). A waypoint at (9, 9) lies on
the 18 m maze grid's edge, and `open_point` indexed outside the grid. It
now searches for the nearest open cell in that case too, and the round
uses waypoints inside the maze.

## Limits

- **Scope.** One route per map, one run per cell, and Bumperbot only.
- **3D SLAM.** Measured on MuJoCo and Gazebo only.

## Reproduce

```bash
docs/status/evidence/v2-slam-2026-12-07/run_round.sh
```

Reports: `slam*.json`. Launch logs, final maps and TF bags are on the SSD
under `robot_lab_runtime/v2-slam-20261207`; hashes, without the bag
databases, are in `runtime-sha256.txt`.
