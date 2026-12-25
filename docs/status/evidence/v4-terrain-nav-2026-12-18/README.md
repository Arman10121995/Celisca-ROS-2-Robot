# V4: legged navigation on generated terrain (December 18, 2026)

**Status: implemented, experimental. On `generated_hills_legged` the legged Nav2 mission passed 13 of 24 cells: Go2
7/9 (Isaac, MuJoCo, Gazebo), A1 5/6, G1 1/6, B2 0/3. Flat `nav_obstacle` 4/4.**

**Correction (December 25).** The navigation map used in this round was mirrored north–south against the terrain:
the blocked slopes were in the wrong places. The heights, the simulated worlds and the localizer's surface were
right. The counts below stand as measured, but they describe navigation on a wrong map. The map is fixed and the
missions were repeated in the [December 25 round](../v4-terrain-nav-moe-2026-12-25/README.md).

**What was built.** Navigation on open terrain did not work:

- **Lidar on hills.** A 2D lidar walking over hills hits the ground, and on `generated_hills` (no walls) every
  return was ground.
- **AMCL drift.** AMCL matched those returns against a map that holds only the steep slopes, and drifted: the
  first Go2 run ended 1.9 m from goal B while AMCL put it 0.25 m away.

Three changes:

1. **`terrain_localization`** (`robot_lab_algorithms`):
   - **Localizing.** It locates the robot by matching each scan's ground hits to the terrain's known surface, and
     owns `map -> odom`.
   - **Filtering.** It republishes `/scan` without ground returns.
   - **AMCL.** AMCL keeps running and reports `/amcl_pose` only.
2. **Leg odometry on slopes.** Stance is judged against the plane of the feet, not gravity.
3. **A legged slope map.** `generated_hills_legged` is the same terrain with slopes blocked above 25°.

**Who it helps.** It works for the quadrupeds. The G1 falls on these hills in 2 of 6 runs, and the B2's planner
cannot reach goals beside the few blocked patches.

## Protocol

**The mission** (`scripts/sim_nav_mission.sh`, as in the
[November 22](../v4-legged-nav-2026-11-22/README.md) and [December 7](../v4-legged-motion-2026-12-07/README.md)
rounds):

1. A detour goal A (path at least 1.25 times the straight line where the map has one).
2. Cancel after 1 m, then resume A.
3. Goal B near an obstacle.
4. **Pass:** both goals within 0.30 m of truth; heading not checked (`--max-yaw-error-deg 0`).
5. **Base frame:** measured at `base`, or `pelvis` for the G1.

**Mode and seeds.** `mode:=nav`, seeds 1–3.

**World.** `generated_hills_legged` (below).

**Cells.** Each robot runs on the backends where its policy walks:

- Go2 on Isaac, MuJoCo and Gazebo;
- A1 and G1 on MuJoCo and Isaac;
- B2 on MuJoCo.

**Regression.** Flat `nav_obstacle` seed 1 for Go2 MuJoCo, A1 MuJoCo and Isaac, and B2 MuJoCo, because the leg
odometry change applies everywhere.

**Build.** One build, `e7ba6c33`, for every cell of the final round (`run_round.sh`, `results/cells.txt`).

## What was implemented

### `terrain_localization`

**Per scan:**

1. **Predict** the pose from the last estimate and the odometry increment.
2. **Search** ±0.3 m (0.05 m step) and ±3° (1° step) for the pose whose hit points lie closest to the surface,
   scored by the trimmed mean height error (80%).
3. **Accept** only a clear minimum: score at most 0.05 m, and at least 2 mm better than the prediction. On flat or
   uniformly sloped ground every pose fits alike, so the odometry carries the estimate.
4. **Blend** halfway toward the match, then publish `map -> odom`, future-dated by 1 s like AMCL.

**Scanner pose.**

- **x, y, yaw:** the estimate.
- **Roll, pitch:** the IMU.
- **Height:** the base rests on its lowest contact. For each foot (a 2 cm sphere) or footprint, the base height that
  puts it on the surface is computed; the largest is the supporting one.

**Beams.**

- **MuJoCo, PyBullet and Isaac** cast level rays from the sensor's position, so their beams are level.
- **Gazebo's GPU lidar** tilts with the body.
- **Gazebo's beam pitch.** Its beams also point 0.40° below the scan plane (fitted below; `beam_pitch_deg`).

**IMU sample and transforms** are taken at the scan's stamp.

**The filter.** Hits less than 0.25 m above the surface, or under it, become `inf`. Nav2's costmaps then see only
objects standing clear of the ground, and keep planning on the static slope map.

**Launch** (`simulated_robot.launch.py`):

- **`terrain_localization:=auto|filter|false`.** `auto` turns it on for a generated terrain in the modes that
  localize on its map; `filter` filters while AMCL localizes.
- **Scan renaming.** The simulator scan becomes `/scan_raw`: a `SetRemap` group on MuJoCo, PyBullet and Isaac, and
  the new `scan_topic` argument of `gazebo.launch.py` on Gazebo.
- **AMCL.** It gets `amcl_tf_broadcast:=false` (new argument of `global_localization.launch.py`).
- **Other maps** are unchanged (`test_terrain_localization_launch.py`).

### Leg odometry on slopes

- **The fault.** `leg_odometry` picked stance feet within 3 cm of the lowest foot along gravity. On a 15° slope a
  Go2's uphill feet stand 0.1 m higher, so only the downhill feet counted.
- **The fix.** With three or more feet, heights are now measured from the least-squares plane through the feet. The
  G1, with two feet, keeps the gravity rule.
- **Replay of recorded Isaac lines** (`analysis/leg-odometry-replay.txt`), straight distance read as a fraction of
  truth:

| Rule | 0° line | 90° line | Flat |
|---|---|---|---|
| Gravity (before) | 0.71 | 0.44 | 0.90 |
| Base frame | 0.86 | 0.65 | 0.90 |
| **Plane of the feet** | **0.91** | **0.81** | **0.90** |
| No height window | 0.91 | 0.80 | 0.90 |

### The legged map `generated_hills_legged`

- **What it is.** `generated_hills` regenerated with `max_slope_deg` 25 (`generated_hills_legged.spec.json`, the
  terrain generator's "Drivable slope limit", also on the GUI page). The height raster is identical (sha256
  `c7965150...`); only the 2D map differs.
- **How much it blocks.** 0.37% of cells, against 10.4% at the default 15°.
- **Why 25°.** The V9 walking round crossed 35° grades with the Go2 and A1 on every backend.
- **What it means for the mission.** With so little blocked, the chooser still finds detours (path 1.25 times the
  straight line), but goal B sits beside small steep patches rather than walls.

## How the design was found (`superseded/`, `probes/`, `analysis/`)

**Rounds before the final design.** All are Go2 on Isaac, seed 1, true error at goals A and B.

| Round | What ran | A / B (truth) | Finding |
|---|---|---|---|
| 1 | AMCL, raw scan, 15° map | 0.46 / 1.92 m | AMCL said 0.29 / 0.25 m; 43% of beams return, all ground |
| 2 | ground filter, beams tilted with the trunk | 0.64 / 0.37 m | Half the ground returns kept |
| 3 | filter with level beams | 0.59 m / aborted | 86% dropped; AMCL has nothing to match on open hills |
| 4 | `terrain_localization`, 15° map | aborted | Estimate within 9 cm of truth; the robot drifted to 0.14–0.30 m from slope cells, inside its 0.70 × 0.36 m footprint, and the planner refused every start ("lethal space") |
| probe | `terrain_localization`, 25° map | 0.11 / 0.27 m | **passed** |

**Flat check in round 2.** Flat `nav_obstacle` passed (0.06 / 0.09 m).

**Measurements behind the design** (`analysis/`):

- **Scan model** (`scan-residuals.txt`). From the true pose, the 33,258 raw Isaac hits of an 8 m line lie within
  3 mm of the generated surface with level beams. With beams tilted with the trunk they are off by up to 1.9 m.
- **Gazebo** (`gzdiag`).
  - **Before the fit.** With tilted beams the hits rose 7 mm per metre of range.
  - **The fit.** 0.403° below the scan plane, after which 4 mm median remained; Isaac fits 0.001°.
  - **Effect.** Uncorrected, the match absorbed it: 0.44 m final error offline, 0.07 m corrected.
- **Offline matching** (`localize-proto.txt`). On the Isaac line, odometry alone ended 0.89 m off; the match 0.025 m
  (0.049 m worst).

**The first full round** (`superseded/5-round-before-fixes/`) was stopped after three bugs, all fixed before the
final round:

- **Gazebo never launched.** The scoped `SetRemap` group hid `gazebo.launch.py`'s launch configurations from the
  event handlers it registers ("launch configuration 'spawn_robot' does not exist"). Fixed in `931c24ba` with the
  `scan_topic` argument.
- **The G1 had no `map -> odom`.** Its spawner stamps the IMU `imu_link`, which its description does not have, and
  the node treated the missing transform as fatal. Fixed in `931c24ba`: the IMU orientation stands for the base, as
  in `leg_odometry`, and the node publishes its odometry estimate whenever scanner geometry is missing.
- **The round script checked the G1 at `base`.** Its root is `pelvis`, as the November round used.
- **Gazebo localization drift** came from the beam pitch, fixed in `e7ba6c33`.

**Files lost.** The first G1 attempts' reports were overwritten by a mistaken `mv`. Their bags remain, and
`NOTE.txt` records their outcome.

## Results (`results/`, build `e7ba6c33`)

**Generated terrain.** Truth / estimate error at the end of each goal, in metres:

| Cell | Seed 1 | Seed 2 | Seed 3 | Passed |
|---|---|---|---|---|
| Go2 Isaac | 0.13/0.18, 0.21/0.19 | A 0.21/0.22; B aborted 1.24 m short | 0.29/0.22, 0.20/0.22 | 2/3 |
| Go2 MuJoCo | 0.16/0.11, 0.23/0.19 | 0.10/0.22, 0.28/0.27 | aborted from the start | 2/3 |
| Go2 Gazebo | 0.20/0.21, 0.19/0.19 | 0.16/0.20, 0.19/0.21 | 0.11/0.11, 0.20/0.21 | **3/3** |
| A1 Isaac | 0.11/0.15, 0.10/0.15 | 0.20/0.30, 0.14/0.16 | 0.16/0.19, 0.14/0.20 | **3/3** |
| A1 MuJoCo | 0.53/0.41, 0.35/0.29 | 0.11/0.11, 0.23/0.18 | 0.15/0.12, 0.19/0.17 | 2/3 |
| G1 Isaac | 0.30/0.05; B aborted | 0.35/0.04, 1.02/0.22 | fell at 11.7 s | 0/3 |
| G1 MuJoCo | fell at 20.1 s | 0.00/0.09, 0.24/0.12 | controller lost `map -> odom` | 1/3 |
| B2 MuJoCo | 0.25/0.07; B no path | A no path | 0.27/0.20, 1.36/0.13 | 0/3 |

**Flat `nav_obstacle`, seed 1.** Go2 MuJoCo, A1 MuJoCo, A1 Isaac and B2 MuJoCo passed (0.02–0.25 m), so the leg
odometry change does not regress flat navigation.

**The failures:**

- **Planner, near-obstacle goal B** (Go2 Isaac s2, B2 s1, G1 Isaac s1).
  - **Go2 Isaac seed 2.** The Go2 approached a steep patch and its footprint entered the inflated lethal zone. The
    hybrid planner refused every start, and the backup recovery did not clear it.
  - **The Go2 on flat ground.** It passed the same goal type 12/12 in December, beside straight box edges.
  - **B2 seed 1.** Its larger footprint found no path to goal B at all.
  - **G1 Isaac seed 1.** Its goal B also had no valid path.
- **Planner, goal A from the start** (Go2 MuJoCo s3, B2 s2). The hybrid planner found no path to goal A from the
  spawn pad. The robot stood: the Go2 crept 1.7 m in two minutes of standing drift.
- **`map -> odom` gaps** (G1 MuJoCo s3).
  - **What happened.** The controller could not transform the robot pose into the plan frame (31 times) until its
    patience ran out.
  - **Why.** That run delivered 95 scans in 54 s of simulation, and the localizer published `map -> odom` only per
    scan.
  - **Fix.** It now republishes the latest correction at 10 Hz (after the round; `postcheck/`).
- **G1 falls** (`analysis/falls.txt`). MuJoCo s1 at 20.1 s and Isaac s3 at 11.7 s, both reaching about 85–98° of
  tilt. No quadruped run tilted more than 20°.
  - **After the fall on MuJoCo.** The lying body's heading jumped 170° while the odometry recorded 106°. The ground
    hits then no longer fit the surface, so the filter kept 15% of them as obstacles.
- **Localization on odometry.**
  - **G1 on Isaac.** From its 0.87 m scanner only 3% of beams return, so it ran on biped leg odometry: estimate
    0.04–0.05 m, truth 0.30–0.35 m at goal A, and 1.02 m at goal B in seed 2.
  - **B2.** It matched 0–51 of up to 791 scans; seed 3 ended goal B 1.36 m from it while estimating 0.13 m.
- **A1 drift after arrival** (MuJoCo s1). It came within 0.11 m and 0.21 m of the goals (closest approach), then
  ended 0.53 m and 0.35 m away. The estimate (0.41 m and 0.29 m) moved with it, so the robot moved after Nav2
  succeeded.

**Localizer activity.** Matched scans per run:

| Robot | Matched |
|---|---|
| Go2 | 30–88 of 99–350 (0 of 591 on the run that never left the flat pad) |
| A1 | 34–98 |
| G1 | 0–17, except 438 of 1398 on the fallen Isaac run |
| B2 | 0–51 |

When no scan matched, the odometry carried the estimate.

## After the round (`postcheck/`)

**The fix.** The localizer now republishes its latest `map -> odom` correction at 10 Hz. Two cells were rerun with
it.

**Results.**

- **G1 MuJoCo seed 3.** No transform errors, and Nav2 reached both goals. By truth goal A ended 0.49 m away (estimate
  0.13 m): the G1's scanner returned no valid hits, so it ran on biped leg odometry. Still a fail.
- **Go2 Isaac seed 1.** Passed again (0.18 / 0.17 m).

**Final-round table.** It keeps the `e7ba6c33` results.

## Limits

- **One terrain.** One world, one seed, three seeds of goals; no other relief or roughness.
- **Known elevation.** The elevation is the generated surface. On a real robot the matcher needs a mapped elevation
  model.
- **Open ground.** Flat or uniformly sloped stretches leave the match without a minimum.
- **Footprint.** The 15° map is still not navigable for the Go2's footprint (round 4); the legged map is the measured
  case.
- **Not in scope.** The G1's falling on slopes is its policy's (V9 recorded one fall on the 35° line). The B2's goal
  reachability and the near-obstacle goal on irregular terrain were not tuned.
- **Gazebo beam pitch.** The 0.40° is fitted on one line with the Go2; its cause in the GPU lidar was not
  investigated.
- **PyBullet.** No PyBullet cells: the policies do not walk there.

## Reproduce

```bash
# generate the legged map once (same seed and surface as generated_hills)
python3 -m robot_lab_utils.terrain_generator --spec docs/status/evidence/v4-terrain-nav-2026-12-18/generated_hills_legged.spec.json
CELLS="$(cat docs/status/evidence/v4-terrain-nav-2026-12-18/results/cells.txt)" \
  docs/status/evidence/v4-terrain-nav-2026-12-18/run_round.sh
python3 docs/status/evidence/v4-terrain-nav-2026-12-18/summarize.py robot_lab_runtime/v4-terrain-nav-20261218/round2
```

**Files.**

- **Logs, traces and bags** are on the SSD under `robot_lab_runtime/v4-terrain-nav-20261218`. Their hashes are in
  `runtime-sha256.txt`.
- **`analysis/`** holds the replay, residual, prototype and diagnostic scripts with their outputs.
