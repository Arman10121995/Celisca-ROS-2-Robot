# I17/V7: MOLAR's loaded lift ride and return (December 7, 2026)

**Status: measured. MOLAR carried a loose 0.5 kg box through the Open-RMF
lift round trip L0 → L1 → L0 three times (3/3). The box stayed on the deck
in every recorded sample and rose 3.00 m with the car.**

## What was open

- **November 20.** The fleet cargo session was measured as far as loaded
  boarding. The box was retained in 184/184 samples, but the ride and return
  were not run
  ([cargo receipt](../r11-molar-fleet-cargo-2026-11-20/README.md)).
- **The unladen round trip** passed the same day, and again 3/3 earlier
  today ([round](../v7-rmf-lift-2026-12-07/README.md)).

## Protocol

- **Session.** The November 20 cargo session: `fleet_facility`, one MOLAR,
  and a loose 0.20 × 0.15 × 0.10 m, 0.5 kg reference box resting on the
  stowed deck by ordinary contact.
  - The fleet controller holds motion until it observes the box retained.
  - Loss of retention latches Stop.
- **Probe.** The Open-RMF round trip (`roundtrip.py`, two patrols) judges each
  arrival by the measured Gazebo pose, zero rates and the active floor map.
- **Cargo audit** (`check_cargo.py`). It requires:
  - the box retained, with no cargo fault, in every sample after the first
    retention;
  - at least 2.9 m of vertical travel;
  - a completed round trip.
- **Runs.** One lock hold per run, ROS domain 117, a fresh Gazebo partition
  per run (`run_case.sh`, `run_round.sh`).

## Results

| Run | L1 arrival | L0 arrival | Samples retained | Box vertical travel | Max drift on the deck |
|---|---|---|---|---|---|
| loaded-1 | 116.1 s, 0.069 m | 227.1 s, 0.067 m | 687/687 | 3.000 m | 7.9 mm |
| loaded-2 | 115.9 s, 0.068 m | 227.1 s, 0.076 m | 687/687 | 3.000 m | 5.4 mm |
| loaded-3 | 116.7 s, 0.077 m | 227.5 s, 0.075 m | 691/691 | 3.000 m | 8.6 mm |

- **Distances** are from the exit target at (2.10, 0).
- **Comparison with unladen.** The loaded trips took about 4–8 s longer than
  the unladen ones (L1 111–113 s, L0 217–220 s).

## Limits

- **Scope.** One robot, one 0.5 kg reference box, Gazebo only.
- **Not covered.** Intentional cargo loss (the Stop latch) and operation
  with a fleet peer.

## Files

- `loaded-*-cargo-result.json`: the audit, with both arrivals.
- `runtime-sha256.txt`: hashes of the launch and probe logs, traces and
  mission files in `robot_lab_runtime/v7-molar-loaded-lift-20261207`.
