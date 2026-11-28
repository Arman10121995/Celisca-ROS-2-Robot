# V9: harder scan faults that force recoveries (November 28, 2026)

**Status: implemented, experimental. These faults force Nav2's recoveries,
which none of the November 22 strata did.** The round runs the same
protocol as the
[November 22 round](../v9-sensor-faults-2026-11-22/README.md):
- Bumperbot's `nav_obstacle` mission on MuJoCo (detour, cancel, resume A,
  near-obstacle goal B), judged by truth;
- goal seeds 1–3, clean plus three faults on `/scan` through
  `sensor_fault_relay`;
- one physics-lock hold per run, at revision 4de20354.

| Condition | Fault (simulation time) | Missions passed | Recovery behaviours |
|---|---|---|---|
| clean | — | **3/3** | 0, 0, 0 |
| scan-delay | every scan 1.0 s late, 20–60 s | **3/3** | 3, 0, 3 |
| near-outliers | 10 % of ranges at 30 % length, 20–60 s | 2/3 | 0, 0, 6 |
| phantom-near | every range 0.6 m short, 20–50 s | 0/3 | 4, 6, 3 |

"Recovery behaviours" counts the spin, back-up and wait actions in the
launch log for seeds 1, 2 and 3.

## What happened

- **Scan delay: recovered.** Two runs needed recoveries and still reached
  both goals.
  - The cost was at resume A: 34.5 s against 26.4 s clean (+8.1 s) on seed
    1, and 34.3 s against 25.1 s (+9.2 s) on seed 3.
  - End errors stayed within 0.13 m.
- **Near outliers: one failure.** Seed 3 aborted both goals.
  - RPP logged "collision ahead" 28 times on phantom points, then
    "Controller patience exceeded".
  - Six recoveries did not clear it, because the fault was still active.
- **Phantom-near: every resume A aborted while the fault was active.**
  - Seed 2: "Starting point in lethal space" four times, then "no valid
    path".
  - Seed 1: RPP collision stops.
  - Seed 3: aborted 0.76 m short.
  - After the fault window, goal B succeeded on seeds 1 and 3 (0.098 and
    0.19 m). Seed 2's goal B aborted within 9 s.

Nav2's recoveries ride out a delayed scan. They cannot outlast a scan that
keeps placing obstacles at or near the robot: the mission's goals abort
before the window ends.

## Remaining

- Recovery-time statistics over more seeds.
- Odometry and IMU faults: the relay handles those message types, but
  none were measured here.
- The other backends.

## Reproduce

```bash
docs/status/evidence/v9-harder-faults-2026-11-28/run_round.sh
```

Reports are here; launch logs, bags and traces are on SSD under
`robot_lab_runtime/v9-harder-faults-20261128`. Their hashes are in
`runtime-sha256.txt`.
