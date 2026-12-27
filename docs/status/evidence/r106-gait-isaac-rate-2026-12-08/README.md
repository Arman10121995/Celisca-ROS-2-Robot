# R10.6 / V7: multi-leg saved-map goals on Isaac at 250 Hz, and the Gazebo hexapod's initial-pose fault (December 8, 2026)

**Status: implemented, experimental.**

- **Isaac.** The hexapod, octopod and centipede now reach their saved-map
  goal on Isaac: 6/6 over two rounds.
  - **Before:** no multi-leg robot had passed there. The octopod ran out of
    the 900 s workload limit 0.113 m from its goal
    ([November 20](../r106-gait-backends-2026-11-20/README.md)).
  - **Change:** the gait launch now runs Isaac physics at 250 Hz instead of
    1000 Hz.
- **Gazebo.** The hexapod passes 2/3, after a fix to the December 6 node
  that sets AMCL's start pose (`gait_initial_pose.py`). That node had
  started AMCL 90° off on Gazebo.

The protocol is the one from November 20: `scripts/qualify_gait_saved_map.py`
maps `nav_empty`, relaunches on the saved map, and sends a goal 0.5 m ahead.
Truth must be within 0.15 m and 0.15 rad and settle for 1 s.

## Isaac at 250 Hz

**Why 1000 Hz was not needed.** The Isaac runtime applies the leg PD
(`joint_pd_config`) as implicit PhysX drives, so the servo stays stable at a
larger step. Only the explicit DC-motor actuator needs small steps.

**Launch** (`gait_simulator.launch.py`):

- A new `physics_rate` argument. Empty means PyBullet 1000 Hz and Isaac
  250 Hz.
- PyBullet is unchanged: Bullet applies the PD explicitly, so it keeps
  1000 Hz.

**Qualifier** (`qualify_gait_saved_map.py`): a new `--launch-arg` option,
passed to every launch.

| Round | Robot | Mapping | Navigation (wall / sim, RTF) | Goal by truth | Result |
|---|---|---|---|---|---|
| `physics_rate:=250.` (`octopod-250`, `hexapod-centipede-250`) | octopod | 37,477 cells | 309 s / 51.1 s, 0.165 | 0.055 m, 0.025 rad | **passed** |
| | hexapod | 32,953 cells | 523 s / 90.9 s, 0.174 | 0.085 m, 0.129 rad | **passed** |
| | centipede | 32,404 cells | 370 s / 50.0 s, 0.135 | 0.138 m, 0.004 rad | **passed** |
| Default, no argument (`default-2`) | hexapod | 32,968 cells | 522 s / 91.8 s, 0.176 | 0.060 m, 0.028 rad | **passed** |
| | octopod | 37,509 cells | 315 s / 52.0 s, 0.165 | 0.052 m, 0.015 rad | **passed** |
| | centipede | 32,661 cells | 362 s / 48.4 s, 0.134 | 0.111 m, 0.063 rad | **passed** |

**Speed.** Isaac ran these robots at 0.13–0.18× real time, against 0.05× at
1000 Hz on November 20. Each 0.5 m goal now fits inside the 900 s workload
limit with 380–590 s to spare. Mapping took 78–91 s of wall time.

## Gazebo hexapod: AMCL started 90° off

**The first repeat** (`superseded/gazebo-hexapod-1-report.json`) timed out.
Nav2 reported "Goal succeeded", but by truth the hexapod was 0.944 m and
1.70 rad from its goal.

**Cause.** Its log read "AMCL started at the current pose: odometry had moved
0.000 m, −90.0 deg".

- `gait_initial_pose.py` (V7, December 6) treated AMCL's configured start
  pose as the odometry origin and composed it with the whole odom → base
  transform.
- On Gazebo, the hexapod's odom → base starts at −90°, because its CAD root
  faces −Y. Every other backend and robot starts at 0°: all earlier runs
  logged 0.0 deg.
- So AMCL started rotated 90°. The hexapod then turned about 97° to
  "reach" the goal.

**Fix.** The node now keeps the first odom → base transform it sees and
applies only the motion since then (`relative_motion`) to the configured
start pose.

- Where odometry starts at identity (MuJoCo, PyBullet, Isaac), the result
  is the same as before. The snake's 0.10 m creep correction is kept.
- Two new unit tests cover it: a rotated odometry frame adds no turn, and
  `relative_motion` inverts `compose`. All 4 tests pass
  (`initial-pose-tests.log`).
- The second repeat was stopped during mapping once the cause was known,
  and has no result.

| Run (after the fix) | Goal by truth | Navigation (wall / sim) | Result |
|---|---|---|---|
| `gazebo-hexapod-fixed-1` | 0.061 m, 0.130 rad | 378 s / 109.8 s | **passed** |
| `gazebo-hexapod-fixed-2` | 0.147 m, 0.065 rad | 297 s / 85.2 s | **passed** |
| `gazebo-hexapod-fixed-3` | — | 580 s / 166.9 s | **not passed**: workload timeout |

**Third run.** This is a localization fault, not the start pose: the node
logged a −90° first sight and no correction.

- **Odometry was fine.** Gait odometry followed the truth heading to within
  0.01 rad throughout (constant −90° offset), and so did AMCL's heading.
- **AMCL jumped.** While the hexapod turned near the goal, AMCL's position
  variance grew (0.33 m² at 115 s). Its estimate then jumped about 1.2 m, to
  (0.20, −1.07), by 122 s, while by truth the robot was 0.09 m from the goal.
  Random-particle recovery is off (`recovery_alpha_* 0`). The jump came from
  the particle cloud spreading during slip-heavy turning in a room whose
  walls are far away.
- **Ending.** Nav2 then steered from the wrong pose. The hexapod kept
  turning (1.2 rad by truth) and never settled.

AMCL on the gait robots in `nav_empty` is open. The earlier note that
odometry missed the turn came from misreading the telemetry's quaternion
fields; it was corrected the same day.

**Three more runs with the filtered scan recorded** (`run_scan_diag.sh`).
The telemetry recorder now also summarizes the relay's filtered `/gait/scan`
(finite returns, nearest range). The aim was to test whether the legs'
own lidar returns reach AMCL.

| Run | Goal by truth | Result | Nearest raw return under 0.4 m | Nearest filtered return |
|---|---|---|---|---|
| `gazebo-hexapod-diag-1` | 0.095 m, 0.080 rad | **passed** | 48 % of navigation scans | 5.490 m |
| `gazebo-hexapod-diag-2` | 0.078 m, 0.138 rad | **passed** | — | 5.489 m |
| `gazebo-hexapod-diag-3` | 0.134 m, 0.124 rad | **passed** | — | 5.484 m |

**Reading.**

- **Legs ruled out.** The raw lidar sees the legs (returns at 0.17–0.21 m
  in about half the scans), but the self-filter removes every one: no
  filtered return came closer than 5.48 m in any of the six recordings
  (mapping and navigation). The legs cannot have moved AMCL.
- **Tally.** With the start-pose fix the Gazebo hexapod passes **5 of 6**.
  The single AMCL jump did not recur and its cause stays unknown.

**Cause found (added December 27, 2026).** The saved maps were turned, so
"slip-heavy turning" above was not the main cause.

- **What was wrong.** On Gazebo the hexapod's odometry starts at −90°, so its
  maps are drawn turned by 90°. The map archive stored only map → odom as the
  start pose, which says 0°. AMCL and the goal conversion therefore used the
  map in the wrong direction.
- **Evidence.** All six Gazebo hexapod maps of this page span x −5.5 to 6.5 m
  and y −6.5 to 5.6 m. The Isaac maps of the same room span y −5.5 to 6.5 m.
  Read in the wrong direction, the y walls are 1 m off. That matches the jump
  to y = −1.07 m.
- **Why five runs still passed.** `nav_empty` is almost square, so most walls
  still matched. The 0.5 m goal was probably reached before AMCL's particles
  moved to the shifted walls; this was not checked run by run.
- **Seen again** in the [relief rooms](../r106-gait-terrain-nav-2026-12-26/README.md),
  where the walls match 62 % turned by 90° and 4 % as stored.
- The five passes above stay as measured. They need a repeat with the
  corrected start pose.

## Limits

- Two Isaac runs per robot and six Gazebo hexapod runs with the fix; one
  map, one goal shape.
- The Isaac multi-leg robots run at 0.13–0.18× real time. A longer route
  needs a longer workload limit than the 900 s contract maximum.
- The octopod and centipede were not repeated on Gazebo. Their November 20
  passes ran before the December 6 node, and their odometry starts at 0°.

## Reproduce

```bash
docs/status/evidence/r106-gait-isaac-rate-2026-12-08/run_probe.sh 250. octopod-250            # explicit rate
docs/status/evidence/r106-gait-isaac-rate-2026-12-08/run_default.sh                          # the Isaac default
docs/status/evidence/r106-gait-isaac-rate-2026-12-08/run_gazebo_fixed.sh                     # unit tests, three Gazebo runs
```

**Files.**

- `run_gazebo.sh` produced the superseded repeat.
- `*-report.json` are the qualifier reports, with their runtime paths
  rewritten.
- Logs, traces and telemetry are on the SSD under
  `robot_lab_runtime/r106-gait-isaac-rate-20261208`. Their hashes are in
  `runtime-sha256.txt`.
