# V6 / I6: TIAGo caster friction on Isaac, swept and left at the source value (December 9, 2026)

**Status: measured; no change adopted.**

- **The question.** Can a higher friction on TIAGo's four fixed caster spheres
  stop the parked Isaac base from creeping without changing how the robot
  drives? The rule set for this change: adopt it only if overall
  functionality stays the same.
- **The answer.** No value does both. Every value that stops the creep also
  takes away driving and turning, so the source friction (0.01) stays.

## Why the base creeps

- **Source friction.** The source TIAGo URDF gives the fixed caster spheres
  (`caster_*_2_link`) friction 0.01.
- **PhysX takes the minimum.** Isaac combines the friction of two touching
  surfaces by taking the lower value, so the casters are almost frictionless.
- **The parked base rolls.** With no command at all, it drifts 2–64 mm in
  120 s (December 8). That creep drags the grasp in the Isaac fetch
  ([round](../v6-isaac-tiago-fetch-2026-12-08/README.md)).
- **Default friction stalls it.** Isaac's default caster friction held the
  parked base. It also stalled the drive: the November 14 drive check
  travelled 0.000 m.

## Sweep (`run_sweep.sh`)

**Method.** For each value, TIAGo was re-provisioned with only the four caster
spheres' Isaac friction changed. The rest of the model stayed at the source.

**Measurements.** On Isaac in `mobile_fetch_lab`, by simulator truth:

- **Parked base:** 120 s with no command (`parked_base_probe.py`, the
  December 8 probe).
- **Base drive:** `base_drive_probe.py`, using `/key_vel`:
  1. 0.1 m/s forward for 6 s, then stop 3 s;
  2. 0.3 rad/s in place for 6 s, then stop 3 s.

| Caster friction | Parked drift, 120 s | Forward in 6 s (0.6 m commanded) | Turn in 6 s (1.8 rad commanded) | Residual after stop |
|---|---|---|---|---|
| **0.01 (source)** | 60.2 mm (wheels rolled 0.36 / 0.98 rad) | **0.277 m** | **0.597 rad** | 0.2 mm/s |
| 0.05 | 1.1 mm | 0.148 m | 0.072 rad | 1.1 mm/s |
| 0.1 | 0.5 mm | 0.000 m | 0.004 rad | 0 |
| 0.2 | 0.0 mm | 0.000 m | 0.000 rad | 0 |

**Reading.**

- **0.05 halves driving.** It cuts the creep 55-fold, but forward travel
  halves and in-place turning drops to an eighth.
- **0.1 and above stall the base.** At 0.1 and 0.2 the base does not move.
  The wheel drive cannot overcome four casters that no longer slide.
- **The trade-off is structural.** The casters are fixed spheres, not
  swivelling wheels. Any friction that holds them still while parked also
  resists the drive.
- **Why the source drive is slow.** Even at 0.01 the base reaches less than
  half the commanded speed (0.277 of 0.6 m). This is the existing Isaac
  behaviour, not a sweep effect.

## Outcome

- **Contract reverted.** The TIAGo drive contract is unchanged.
  `sweep-tiago-contract.patch` is the temporary change the sweep used: an
  environment variable setting the four caster values.
- **Installed model identical.** TIAGo was re-provisioned afterwards and its
  installed model is the same content hash as before the sweep (`b2f55f13…`,
  the model the November 14 TIAGo evidence names).
- **The Isaac spawner keeps the option.** It accepts
  `isaac_source_friction_override` in a drive contract, a map of link names
  to friction in [0, 2]. Names must be links with source friction. No robot
  uses it, so no behaviour changes.
- **Still open.** The Isaac parked creep remains, and so does the Isaac fetch
  (0/2 on December 8). A real fix needs swivelling caster joints in the
  Isaac model (the source models the casters as fixed spheres), or a
  holding brake while parked. Both are model changes beyond a friction
  value.

## Files

- **Scripts.** `run_sweep.sh`, `parked_base_probe.py`, `base_drive_probe.py`,
  `sweep-tiago-contract.patch`.
- **Superseded.** `isaac_drive_probe.py`, the November 14 joint-command probe.
  Its commands no longer reach today's articulation interface: on the 0.01
  control, every joint stayed at its start.
- **Results.** `results/` holds the parked and drive reports.
- **Runtime.** Launch logs are on the SSD under
  `robot_lab_runtime/v6-tiago-caster-20261209`. Their hashes are in
  `runtime-sha256.txt`.
