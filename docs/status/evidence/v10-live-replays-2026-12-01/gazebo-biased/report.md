# R7.3 replay of simulator scans

Revision `8db377f`; map nav_maze; 3 runs; 5 scans/s replayed; localizers start at truth; odometry with the benchmark bias model (seed 1).

| Localizer | Position RMSE (m) | p95 (m) | Max (m) | Heading RMSE (deg) | Lost (>0.5 m) | Compute p50 / max p99 (ms) |
|---|---|---|---|---|---|---|
| dead_reckoning | 0.384 | 0.579 | 0.601 | 2.58 | 16.3% | 0.01 / 0.03 |
| icp_point_to_point | 0.037 | 0.060 | 0.066 | 0.64 | 0.0% | 2.61 / 7.94 |
| icp_point_to_line | 0.046 | 0.079 | 0.086 | 0.87 | 0.0% | 2.91 / 6.88 |
| ndt | 0.047 | 0.085 | 0.095 | 0.93 | 0.0% | 4.84 / 12.71 |
| correlative | 0.051 | 0.078 | 0.093 | 1.15 | 0.0% | 6.95 / 7.49 |
