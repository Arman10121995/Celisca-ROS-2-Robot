# V2: the two failing Gazebo cells again, with the localization health monitor (December 1, 2026)

**Status: small_house passed 3/3. simple_office failed 0/3 until its cause
was found: a 0.5 m spawn drop left Bumperbot spinning its wheels in the floor
for 6 s. With a 0.1 m spawn it passes 2/3. In the first round the monitor
flagged three of the four reported successes that were wrong in truth, but
its scores in this sparse room are not usable.** On November 28,
Gazebo small_house passed 1 of 3, and simple_office failed with Nav2
reporting resume A reached 4.9 m off in truth
([round](../v2-more-maps-2026-11-28/README.md)).

The setup:
- the same Bumperbot mission (`scripts/sim_nav_mission.sh`) on goal seeds
  1–3, judged by truth at 0.30 m and 15°;
- `localization_health:=true`, recording the scan-to-map score with each
  goal result ([monitor](../v9-localization-health-2026-12-01/README.md));
- revision fc680b4e, one lock hold per run.

| Run | Resume A: truth, estimate vs truth, health | Goal B: truth, estimate vs truth, health | Mission |
|---|---|---|---|
| small_house 1 | 0.053 m, 0.05 m, 0.957 | 0.070 m, 0.03 m, 0.975 | **pass** |
| small_house 2 | 0.092 m, 0.06 m, 0.903 | 0.084 m, 0.03 m, 0.925 | **pass** |
| small_house 3 | 0.040 m, 0.02 m, 0.904 | 0.084 m, 0.04 m, 0.874 | **pass** |
| simple_office 1 | reported reached, **3.71 m**, 3.73 m, **0.044** | aborted 1.03 m off | fail |
| simple_office 2 | reported reached, **0.334 m**, 0.31 m, 0.714 | reported reached, **0.452 m, 20°**, 0.49 m, **0.300** | fail |
| simple_office 3 | reported reached, **0.633 m**, 0.63 m, **0.075** | reported reached, 0.040 m, 0.08 m, **0.444** | fail |

Bold marks truth failures and flags below 0.6.

- **Gazebo small_house: 3/3 here.** Seed 1 logged one "Failed to make
  progress" and recovered. The cell now stands at 4 of 6 runs, across two
  failure modes (heading not settling, RPP collision stops) and four
  passes. It is not stable yet.
- **Gazebo simple_office: 0/3, the same AMCL drift.** In each run the
  estimate differed from truth by about the truth error, so localization,
  not control, failed. The room has no walls, only four pieces of furniture
  and a floor board.
- **The monitor on simple_office:**
  - It flagged three of the four reported successes that failed in truth:
    3.71 m, 0.63 m, and 0.45 m with 20°.
  - It missed seed 2's resume A, 0.334 m off, which scored 0.714 (healthy).
  - It flagged seed 3's goal B at 0.444 although the robot was 0.04 m from
    the goal and its estimate 0.08 m from truth. In this sparse room the
    scan agrees poorly with the map even near the right pose.
  - Its calibration (nav_maze, walls everywhere) does not carry over to an
    open room unchanged.
- **The monitor on small_house** scored every goal healthy (0.87–0.98).

## Cause of the simple_office drift: the spawn height

`odom_drift.py` compares the EKF's `odom → base_footprint` heading with
simulator truth in each run's TF bag.

| Gazebo run | Odometry heading error at 10 s | Turned by then |
|---|---|---|
| simple_office, Nov 28 (2 runs) and Dec 1 seeds 1–3 | 12–45° | 17–64° |
| small_house seeds 1–3 | ≤ 0.2° (≤ 0.5° after 1444°) | 8–28° |
| nav_warehouse, Nov 28 | 0.4° | 45° |

The second-by-second trace showed what happened:
- simple_office spawned Bumperbot at z = 0.5 m. It landed with its base
  16 mm into the floor.
- For 6 s it stayed put in truth (x 0.001 → 0.009 m) while commanded at
  0.25 m/s. Its wheels spun, and wheel odometry integrated 1.33 m and −42°
  that never happened.
- AMCL could not correct that in a room with no walls.
- small_house spawns at z = 0 and the nav worlds at 0.1.

Two floor changes were tried first and did not fix it
(`floor-trials/`, world edits reverted):
- **High floor friction on the plane** (mu 100/50, as in nav_obstacle):
  4.7° at 10 s, but 30.7° at 70 s.
- **A 20 × 20 m box floor:** 46° at 10 s.

**Fix:** simple_office's spawn z in `sim_maps.yaml` is now 0.1. Rerun on
Gazebo seeds 1–3 (`spawn-fix/`, `run_spawn_fix.sh`):

| Seed | Odometry heading error | Resume A (truth / estimate vs truth / health) | Goal B | Mission |
|---|---|---|---|---|
| 1 | ≤ 0.4° after 452° | 0.118 m / 0.13 m / 0.232 | 0.126 m / 0.09 m / 0.175 | **pass** |
| 2 | ≤ 0.9° after 988° | 0.083 m / 0.06 m / 0.105 | **0.567 m, 18°** / 0.55 m / 0.284 | fail |
| 3 | ≤ 0.4° after 1301° | 0.125 m / 0.20 m / 0.055 | 0.062 m / 0.11 m / 0.429 | **pass** |

- **The start error is gone.** Gazebo simple_office now passes 2/3; it
  was 0/5 before.
- **Seed 2 still drifted 0.55 m and 18° at goal B,** with good odometry.
  An open room with four objects stays a weak AMCL case.
- **The health monitor is unusable in this world.** It scored every goal
  low (0.05–0.43), including estimates within 0.06–0.2 m of truth.
  - Most beams find no mapped surface within 0.15 m here.
  - A likely cause, not checked: the 0.04 m and 0.3 m map slices do not
    match the furniture at the lidar's height.
  - Its nav_maze calibration does not apply to this world.

Three more worlds spawn at z = 0.5: residential_demo, warehouse_demo and
bigger_warehouse. They are checked separately.

## Reproduce

```bash
docs/status/evidence/v2-gazebo-health-2026-12-01/run_round.sh
docs/status/evidence/v2-gazebo-health-2026-12-01/run_spawn_fix.sh
python3 docs/status/evidence/v2-gazebo-health-2026-12-01/odom_drift.py <run>.json ...   # in the run directory
```

Reports are here. Launch logs and TF bags are on SSD under
`robot_lab_runtime/v2-gazebo-health-20261201`, with hashes in
`runtime-sha256.txt`.
