# V7: the Open-RMF lift round trip, repeated (December 7, 2026)

**Status: measured. MOLAR rode `fleet_facility`'s lift L0 → L1 → L0 through
the normal Open-RMF patrol interface 3/3. Each arrival was settled, on the
right floor and map, within 0.075 m of the exit target.**

## Protocol

This is the November 20 round trip
([r11-molar-rmf-return](../r11-molar-rmf-return-2026-11-20/README.md)),
unchanged.

- **Launch.** `shared_world.launch.py` with the MOLAR transport session,
  `navigation:=true rmf:=true`, on Gazebo Fortress.
- **Probe.** `roundtrip.py` sends two RMF patrols, so the L1 arrival can be
  measured on its own before the return.
- **Checks.** Each arrival is judged by the measured Gazebo pose: position,
  floor height, zero measured rates and the active floor map.
- **Runs.** One lock hold per run, ROS domain 117, a fresh Gazebo partition
  per run (`run_case.sh`, `run_round.sh`).

## Results

| Run | L1 arrival | Position (m) | L0 arrival | Position (m) |
|---|---|---|---|---|
| rmf-1 | 112.8 s | (2.160, 0.003, 3.000) | 219.8 s | (2.157, 0.021, 0.000) |
| rmf-2 | 111.6 s | (2.174, 0.004, 3.000) | 219.0 s | (2.161, 0.020, 0.000) |
| rmf-3 | 111.3 s | (2.168, −0.010, 3.000) | 216.9 s | (2.160, 0.019, 0.000) |

- **Positions.** From the exit target at (2.10, 0): L1 0.060–0.074 m and L0
  0.058–0.064 m. Heading was within 0.03 rad of π.
- **Rates and maps.** Measured rates were zero at each arrival, on
  `map_L1.yaml` and `map.yaml` respectively.
- **Comparison.** November 20 gave L1 at 115.1 s and 0.075 m, and L0 at
  223.7 s and 0.069 m.

## Limits

- **Scope.** One robot without payload, on Gazebo only.
- **Not covered.** A mixed fleet, payload carriage, an occupied-lift
  drive-out and the GUI's combined patrol macro.

## Files

- `rmf-*-mission.json`: the probe's results, with lift events and the
  facility, fleet and RMF references.
- `runtime-sha256.txt`: hashes of the launch logs, probe logs and traces in
  `robot_lab_runtime/v7-rmf-lift-20261207`.
