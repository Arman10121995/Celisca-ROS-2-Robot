# V7: the snake's saved-map registration was 0.3 rad off; fixed, 3/3 on MuJoCo (December 8, 2026)

**Status: implemented, experimental.** `lab_snake` now reaches its saved-map
goal 3 of 3 on MuJoCo:

- **Accuracy:** 0.036, 0.043 and 0.070 m and at most 0.025 rad from the goal
  by truth.
- **Time:** about 55 s of simulation each.
- **Before:** 2/3 on December 7, with passes 0.125–0.138 m out and a failure
  that shuffled for 400 s.

The cause was not near-goal control. Every snake map had been registered to
the world 0.28–0.31 rad off. The scan relay had been feeding slam_toolbox
scans whose angle grid changed from scan to scan.

The protocol is unchanged: `scripts/qualify_gait_saved_map.py --robots
lab_snake` maps `nav_empty`, relaunches on the saved map, and sends a goal
0.5 m ahead. Truth must be within 0.15 m and 0.15 rad and settle for 1 s.

## 1. Turning radius (`run_turns.sh`, `run_bias.sh`, `turns/`)

The snake planner's 2 m minimum turning radius dated from October and had
never been measured. `snake_odometry_probe.py` (the November 20 probe)
drove constant commands for 40 s on MuJoCo; the radius is path length over
heading turned, by truth.

| Yaw bias | Command (m/s, rad/s) | Speed | Yaw rate | Radius |
|---|---|---|---|---|
| 0.07 (old) | 0.08, +0.1 | 0.098 | 0.047 | 2.07 m |
| 0.07 | 0.08, −0.1 | 0.098 | −0.040 | 2.42 m |
| 0.07 | 0.08, +0.05 | 0.098 | 0.025 | 3.87 m |
| 0.07 | 0.04, +0.1 | 0.059 | 0.034 | 1.73 m |
| **0.14** | 0.08, ±0.1 | 0.098 | **0.091 / −0.086** | **1.07 / 1.14 m** |
| 0.21 | 0.08, ±0.1 | 0.098–0.099 | 0.135 / −0.131 | 0.72 / 0.75 m |

**Reading.**

- The 2 m radius was right for the old law, which turned at about half the
  commanded rate.
- **Bias 0.14.** The per-joint curvature bias (0.07 rad at full yaw) is now
  `yaw_bias` in the snake's `gait.yaml`, set to 0.14. The yaw rate then
  follows the command (0.086–0.091 for 0.1 rad/s) and speed is unchanged.
- **Planner radius.** The snake planner's minimum turning radius is now
  1.2 m (measured 1.07–1.14 m, plus a margin). A 0.5 m goal with 0.05 m of
  sideways error then fits a forward S-curve (0.49 m) instead of needing a
  cusp.

## 2. The registration fault

**Both runs with only the radius change failed** (`superseded/nav-mujoco-*`,
"operator interrupted" after 400 s). In run 1 the snake was 0.016 m and
0.079 rad from the goal by truth at 162 s, but Nav2 never accepted it.

**What the traces showed.**

- **Odometry was exact.** Odometry heading followed truth to within
  0.011 rad, both while mapping and while navigating.
- **AMCL started 0.30 rad off and converged to the truth.** The
  saved-map registration (`initial_pose_in_map`, SLAM's map → odom at save)
  had a 0.28–0.31 rad yaw in **every** snake map since at least December 7,
  against 0.000 for the multi-leg robots. AMCL started at that heading and
  over about 150 s converged to the true one. The goal had been converted
  to map coordinates with the wrong registration, so its heading was 0.3 rad
  off and could never be satisfied.
- **The saved map's walls are axis-aligned (0.0°),** so the map frame has
  the world's heading, and the registration was what was wrong.
- **December 7 hid the fault.** AMCL stayed at the wrong 0.3 rad (up to
  0.44), so Nav2 accepted goals 0.12–0.14 m off by truth or shuffled at
  cusps.

**Cause.** `gait_sensor_relay.py` builds the snake's virtual drive scan by
rotating each scan into a fixed mounting frame, and it did so by adding the
head's yaw to `angle_min` and `angle_max`.

- **AMCL** reads `angle_min` from every scan, so it saw the scans correctly.
- **slam_toolbox** fixes each laser's angles from the first scan it
  registers ("Registering sensor" appears once in the log). It therefore
  read every later scan with stale angles, and its map → odom absorbed the
  head's mean rotation while mapping.

**Fix.** `rotated_ranges` keeps the angle grid fixed and rotates the scan by
shifting each beam to its nearest source beam (circularly for a full turn,
+inf at the edges of a partial scan). The quantization is at most half a
beam, 0.5° for the 360-beam lidar. Two unit tests cover it, and 10 relay
and serpentine-contract tests pass (`fixscan-tests.log`). Only serpentine
robots use the virtual drive scan.

## 3. Results with the three changes (`run_fixscan.sh`)

| Run | Map | Registration yaw | Goal by truth | Navigation (sim) | Result |
|---|---|---|---|---|---|
| fixscan-mujoco-1 | 33,098 cells | −0.003 rad | 0.036 m, 0.025 rad | 56.3 s | **passed** |
| fixscan-mujoco-2 | 37,754 cells | −0.003 rad | 0.043 m, 0.022 rad | 53.6 s | **passed** |
| fixscan-mujoco-3 | 32,818 cells | 0.000 rad | 0.070 m, 0.017 rad | 57.2 s | **passed** |

**Attribution.** These runs combine the scan fix, the 0.14 yaw bias and the
1.2 m radius; the changes were not tested separately. The scan fix removed
the 0.3 rad registration error that every earlier snake run carried, which
is the likely main cause of the improvement.

## 4. PyBullet: odometry repaired, saved-map goal 2/2

`run_pybullet.sh` (superseded): with only the changes above, PyBullet mapped
for the first time (41,208 cells; it failed on November 20 and December 6).
The gait controller then interrupted navigation at 38 s with "Rolling
odometry inconsistent/stale", 0.32 m from the goal.

**Three odometry causes, found from the run's telemetry and an offline
replay of the rolling fit.**

1. **Only a few wheels count as support.**
   - PyBullet's rigid contacts load about 4 of the 20 wheels (about 10 N
     each). The rest read 0 N while on or within millimetres of the floor;
     MuJoCo spreads the load over all 20.
   - `serpentine_odometry.py` now counts a wheel as support for 0.3 s of
     simulation after its last contact.
   - The same fact made the gait controller refuse Arm ("Insufficient
     measured foot support", half the wheels). Serpentine robots now need
     three loaded wheels carrying at least 90 % of the measured normal force.
     The 2 N body-contact refusal is unchanged, and legged robots keep their
     rule.
2. **Free-spinning wheels.** A lightly loaded passive wheel spins at
   5–7 rad/s (0.2 m/s at the rim) while the snake moves at 0.05–0.1 m/s.
   `encoder_velocity` gained `max_outliers`; the snake drops up to two
   disagreeing wheels and always keeps three. In a replay this cut failed
   fits from 140 to 19 of 1,240.
3. **A stale IMU sample.** The PyBullet spawner publishes joint states just
   before the IMU of the same tick, so the odometry paired each joint sample
   with the previous tick's yaw rate, while the head swings at up to
   1.4 rad/s. The node now holds a joint sample until the IMU sample of its
   own instant arrives. A held sample whose IMU never comes is processed as
   before when the next sample arrives.

4. **Unloaded wheels hardly turn.**
   - A drive probe on PyBullet (`run_scale.sh`, 40 s, `scale/`) measured the
     odometry at only **48 %** of the distance driven straight and 66 %
     while turning.
   - The held support wheels that carry no load barely rotate, and with
     equal weights they pulled the fit down.
   - Each wheel is now weighted by its contact load plus 0.05 N, and the
     consistency check covers the substantially loaded wheels. That brought
     69 % straight and 80 % turning.
   - **Remaining shortfall.** It comes from the loaded wheels themselves:
     PyBullet's passive cylinders partly skid under the wave.
   - **MuJoCo.** All 20 wheels carry equal load there, so its fit is
     unchanged.

**Tests.** The serpentine contract test covers the outlier drop and the
load weighting (9 tests pass, `weight-tests.log`).

| Round | Navigation samples rejected | Result |
|---|---|---|
| `fixscan-pybullet-1` (no odometry change) | 200 of about 800 | interrupted at 38 s, 0.32 m away |
| `hold-pybullet-1/2` (support hold) | — / 200 of 600 | Arm refused / interrupted at 26 s (0.037 m at closest) |
| `robust-pybullet-1/2` (+ Arm rule, outliers) | 70 of 570 | interrupted at 30 s, 0.038 m away |
| `sync-pybullet-1/2` (+ matched IMU) | 31 of 2,736 / 34 of 1,872 | interrupted at 172 s / 119 s: AMCL 0.27–0.34 m short along the track while truth was within 0.01–0.06 m of the goal |
| **`weight-pybullet-1/2`** (+ load weights) | — | **passed: 0.142 m, 0.014 rad (41 s); 0.150 m, 0.054 rad (139 s)** |

- **First PyBullet passes.** These are the snake's first PyBullet
  saved-map passes, after it failed on November 20 and December 6.
- **Close to the limit.** Both ended near the 0.15 m contract: odometry
  still measures 20–30 % short, and in `nav_empty` the walls are too far
  to correct along-track error.
- **The gate is unchanged:** after a long approach the rare rejected
  samples can still add up past its 0.05 m allowance.
- **Earlier write-up corrected.** An earlier note said PyBullet odometry
  overstated distance by about 9 %. That compared differently sampled
  zig-zag paths; the drive probe shows it understates.

**MuJoCo regression with all changes** (`weight-mujoco-1/2`): **passed**
(0.127 m, 0.104 rad; 0.079 m, 0.003 rad). With every change but the load
weights (`sync-mujoco-1/2`), it also passed (0.093 m and 0.058 m).

## Limits

- **Few runs.** MuJoCo has seven passing runs with the registration fix
  and PyBullet two passing; one map, one goal shape. The PyBullet passes
  are near the contract limit, because its passive wheels still skid
  (odometry measures 69–80 % of the distance).
- **Bias trade-off.** The 0.14 yaw bias makes the body more curved in
  turns; terrain and obstacle maps were not re-run.
- **Older saved snake maps** keep their wrong registrations. They should
  be re-acquired.

## Reproduce

```bash
docs/status/evidence/v7-snake-radius-2026-12-08/run_turns.sh      # radius at the old bias
docs/status/evidence/v7-snake-radius-2026-12-08/run_bias.sh       # radius at 0.14 / 0.21 (restores gait.yaml)
docs/status/evidence/v7-snake-radius-2026-12-08/run_fixscan.sh    # three saved-map runs
```

**Files.**

- `run_round.sh` produced the superseded runs; `run_hold.sh` and
  `run_robust.sh` produced the superseded PyBullet rounds
  (`superseded-pybullet/`, which also holds the `sync` round);
  `run_weight_all.sh` (scale probes, then `run_weight.sh`) is the final
  round. The robust
  round's MuJoCo run was stopped after an odometry edit made mid-run. The third of them was
  stopped once the cause was found: it would have mapped with the old relay
  and navigated with the new one.
- Reports are here, with runtime paths rewritten. Logs and traces are on
  the SSD under `robot_lab_runtime/v7-snake-radius-20261208`. Their hashes
  are in `runtime-sha256.txt`.
