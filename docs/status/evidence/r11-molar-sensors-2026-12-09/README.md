# R11 / V8 / I17: MOLAR's safety scanners placed from the manufacturer's description (December 9, 2026)

**Status: implemented, experimental.**

- **Scanner layout.** MOLAR (`molar_hri`) and the bare ProBOT L (`probot_l`)
  now carry the scanner layout from the ASTI ProBOT L technical description:
  - the front scan plane is at 12 cm (was 13 cm);
  - a reverse scanner at 8 cm publishes `/scan_rear` on Gazebo;
  - Nav2 uses it as a second obstacle source.
- **Validation.** The CELISCA Nav2 mission passed 3/3 with the new layout, and
  the Bumperbot regression run passed.
- **Dynamics.** Identified dynamics remain impossible: there are no logs from
  the real robot. Below, the simulated limits are checked against the
  published specification instead.

## Sources

- **Technical description.** `Technical_Description_ProBOT-L_IC_EN_20220524_V1.2.pdf`
  (ASTI Mobile Robotics, in the local `documents/ASTI/Manuals` collection):
  - §3.4.1.2 front safety scanner: 250° field of view; "the installation
    height is 12 cm, so that also lying persons are recognized";
  - §3.4.1.3 lateral scanners: an option;
  - §3.4.1.4 reverse scanner: 8 cm installation height, 170° field of view;
  - the speed and accuracy table;
  - the safety-field table.
- **Operating manual.** `BA_ProBOT-L_AGV_IC_EN_V2.0.pdf`, with the same
  scanner description.
- **Which options MOLAR has.** The November 10 photo review recorded that
  MOLAR has the reverse scanner fitted and no lateral scanners.
- **Positions.** The scanner positions in the vehicle come from the MOLAR HRI
  CAD (`/workspace/molar_voice/design/MOLAR_HRI_CAD_v2/scripts/robot_geometry_ocp.py`):
  the front optical window at x = 0.340 m and the rear scanner at
  x = −0.302 m. The heights are now the manual's scan planes instead of the
  housing centres.
- **The "MOLAR HRI Redesign" chat.** It is a Claude Code session whose
  transcript is not on this machine. Its outputs are the `molar_voice` CAD
  and the fleet-map notes, which this work used.

## Changes

| Part | Before | Now |
|---|---|---|
| Front scanner (`laser_link`) | x 0.340, z 0.130 | x 0.340, **z 0.120** (scan plane 12 cm) |
| Reverse scanner (`rear_scanner_link`) | frame only, z 0.085, no sensor | z **0.080**, Gazebo `gpu_lidar` on **`/scan_rear`**: ±60°, 181 beams, 0.05–12 m, 10 Hz |
| `probot_l` front Gazebo scan | 360°, 540 beams | ±105°, 315 beams, as `molar_hri` since November 15 |
| Nav2 (`molar_hri.yaml`) | obstacle layer from `/scan` | both costmaps: `observation_sources: scan scan_rear` |
| Gazebo bridge | — | `/scan_rear` (`gz.msgs.LaserScan` to ROS) |

**What is unchanged.**

- **Provisioner.** `scripts/provision_molar_hri.py` writes the same layout.
- **Other backends.** The ported backends keep the 360° configured scan,
  whose rays exclude the robot.
- **Localization.** AMCL still uses `/scan` only.

**Why ±60° and not 170°.** A first round simulated the full 170°
(`superseded/scan-molar_hri-170deg.json`). Beyond about ±62° its beams hit
MOLAR's own rear hull at 0.05–0.2 m, which would mark the robot as an obstacle
behind itself. The front scanner had the same problem beyond ±105° on
November 15. The simulated hull is a CAD envelope. On the real vehicle the
scanner looks out through a cut-out, which the CAD does not model.

## Scan check (`scan_probe.py`, Gazebo `nav_empty`)

| Robot | `/scan` | `/scan_rear` |
|---|---|---|
| `molar_hri` | ±105°, 315 beams, nearest return 5.5 m, **0 beams within 0.5 m** | ±60°, 181 beams, **no return** (open floor behind) |
| `probot_l` | ±105°, 315 beams, nearest return 5.5 m, 0 within 0.5 m | ±60°, 181 beams, no return |

Neither scanner sees the robot itself.

## Missions (`run_round.sh`, Gazebo)

**Protocol.** `scripts/sim_nav_mission.sh`, the same as on December 6 (V8):

1. a detour goal, cancelled and resumed;
2. a near-obstacle goal;
3. judged by simulator truth.

Both costmaps reported `Subscribed to Topics: scan scan_rear`.

| Run | Goal A error (truth) | Goal B error (truth) | AMCL error at A / B | Result |
|---|---|---|---|---|
| CELISCA seed 1 | 0.208 m | 0.195 m | 0.29 / 0.14 m | **passed** |
| CELISCA seed 2 | 0.049 m | 0.103 m | 0.03 / 0.20 m | **passed** |
| CELISCA seed 3 | 0.122 m | 0.226 m | 0.10 / 0.30 m | **passed** |
| Bumperbot `nav_obstacle` seed 1 (regression) | 0.094 m | 0.109 m | — | **passed** |

**Comparison with December 6** (`v8-lethal-start-2026-12-06`, same seeds, no
rear scanner).

- **December 6 errors.** Truth errors were 0.033–0.147 m (mean 0.085 m);
  now 0.049–0.226 m (mean 0.150 m).
- **Most of the difference is localization.** AMCL's distance from truth at
  the goals rose from 0.03–0.23 m to 0.03–0.30 m.
- **Heading errors repeat** almost exactly between the rounds (for example
  8.4° against 11.1°, and 10.35° against 10.13°).
- **The cause is not attributed.** Three runs a side cannot attribute this.
  The rear scanner does not feed AMCL; the front scan plane moved 1 cm.
- **The goals remain well inside the mission's limits.**

## Dynamics against the specification

The real robot's acceleration and braking were not available as data, and no
motion logs from it exist. Identification therefore needs logs from the
physical robot. The simulated limits sit inside the published envelope:

| Quantity | ProBOT L specification (V1.2) | Simulation (`molar_hri`) |
|---|---|---|
| Driving speed | max. 1.2 m/s | 0.25 m/s (controller and Nav2 limit) |
| Reverse speed | 0.3 m/s | within 0.25 m/s |
| Turning | rotates on the spot (differential drive) | 0.5 rad/s, on the spot |
| Acceleration | not published | 0.3 m/s² (0.5 rad/s²) |
| Navigation accuracy | ±50 mm, 3° | missions judged at the mission limits; above: 0.05–0.23 m |
| Safety fields | none below 0.3 m/s; 63 / 90 / 120 cm ahead at 0.3 / 0.6 / 1.0 m/s | not modelled (the simulated robot never exceeds 0.25 m/s, field 1) |

**Accuracy gap.** The simulated stack is far less accurate than the
specification's ±50 mm. It localizes with AMCL on a lab-made map, not with the
vehicle's own navigation. That is a known gap, not a modelling claim.

## Limits

- **Gazebo only.** The reverse scanner exists only in Gazebo. The other
  backends have no `/scan_rear`, so their costmaps observe `/scan` only.
- **Measured extrinsics.** None: the positions come from the CAD and the
  manual. A physical survey remains.
- **Few runs.** Three missions on one map. `probot_l` was scan-checked only;
  no Nav2 mission was run.

## Files

- **Scripts and results.** `scan_probe.py`, `run_round.sh`,
  `scan-*.json`, `missions/` (reports with runtime paths rewritten),
  `superseded/scan-molar_hri-170deg.json`.
- **Runtime.** Launch logs, traces and transform bags are on the SSD under
  `robot_lab_runtime/r11-molar-sensors-20261209`. Their hashes are in
  `runtime-sha256.txt`.
