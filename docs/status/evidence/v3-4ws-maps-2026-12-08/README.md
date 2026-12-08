# V3: four-wheel steering and mecanum on more maps (December 8, 2026)

**Status: 40 of 40 passed (measured).** This closes V3's "more maps for
4WS/mecanum".

**What ran.** The November 21 four-wheel-steering and mecanum mission
([round](../v3-4ws-matrix-2026-11-21/README.md)), on two more cases:

- `nav_warehouse` with seed 1, a map these robots had not run before;
- `nav_obstacle` with seed 2, a second seed after November's seed 1.

**Robots.** `four_wheel_steer_car` in its four steering patterns, and
`mecanum_car`. Each pattern runs on Gazebo, MuJoCo, PyBullet and Isaac.

**Protocol.** `scripts/sim_nav_mission.sh` with
`CHECK_ARGS="--seed N --robot-radius 0.35"`:

1. a detour goal A;
2. a cancel, then a resume;
3. a near-obstacle goal B.

Each goal must end within 0.30 m and 15° by truth. One run per cell, one
simulator at a time, each under the physics lock (`run_round.sh`).

## Results

Values are goal A / goal B errors by truth, in metres. Every heading error
is within 4.3°.

**`nav_warehouse`, seed 1**

| Backend | ackermann | in_phase | crab | pivot | mecanum |
|---|---|---|---|---|---|
| MuJoCo | passed (0.015 / 0.131) | passed (0.046 / 0.123) | passed (0.033 / 0.130) | passed (0.033 / 0.166) | passed (0.028 / 0.142) |
| PyBullet | passed (0.058 / 0.110) | passed (0.035 / 0.101) | passed (0.022 / 0.063) | passed (0.040 / 0.078) | passed (0.058 / 0.154) |
| Gazebo | passed (0.092 / 0.166) | passed (0.049 / 0.141) | passed (0.021 / 0.144) | passed (0.035 / 0.137) | passed (0.022 / 0.171) |
| Isaac | passed (0.048 / 0.111) | passed (0.074 / 0.117) | passed (0.023 / 0.115) | passed (0.028 / 0.151) | passed (0.028 / 0.112) |

**`nav_obstacle`, seed 2**

| Backend | ackermann | in_phase | crab | pivot | mecanum |
|---|---|---|---|---|---|
| MuJoCo | passed (0.040 / 0.161) | passed (0.058 / 0.169) | passed (0.015 / 0.125) | passed (0.046 / 0.135) | passed (0.085 / 0.127) |
| PyBullet | passed (0.030 / 0.153) | passed (0.065 / 0.118) | passed (0.049 / 0.125) | passed (0.068 / 0.062) | passed (0.034 / 0.160) |
| Gazebo | passed (0.023 / 0.113) | passed (0.053 / 0.109) | passed (0.028 / 0.170) | passed (0.021 / 0.088) | passed (0.015 / 0.228) |
| Isaac | passed (0.068 / 0.141) | passed (0.046 / 0.101) | passed (0.083 / 0.157) | passed (0.047 / 0.089) | passed (0.031 / 0.163) |

The largest error was Gazebo mecanum goal B on `nav_obstacle`, 0.228 m.

## Index and matrix

- **Index.** `mission-batch.yaml` adds the 40 reports to the runtime
  evidence index, which now holds 914 records. Source hashes are in
  `runs/source-hashes-ac1f2def.json`.
- **Matrix.** The regenerated support matrix has **386 measured cells**
  ([matrix](../support-matrix-2026-12-08/README.md)). The 20
  `nav_warehouse` cells are new; the `nav_obstacle` cells re-measure ones
  already in it.
- **Revision.** The build installed at the start was `ac1f2def`. Commits
  made during the round changed none of the batch's source files except
  `sim_maps.yaml`, which gained an unrelated aerial map entry.

## Limits

- One run per cell, two maps.
- Other maps and seeds remain untested.

## Files

- **Reports.** `runs/<sim>_<pattern>_seed<N>_<map>.json`, one per cell.
- **Scripts.** `run_round.sh`; `progress.txt` holds the exit codes.
- **Runtime.** Traces, launch logs and checker output are on the SSD under
  `robot_lab_runtime/v3-4ws-maps-20261208`. Their hashes are in
  `runtime-sha256.txt`.
