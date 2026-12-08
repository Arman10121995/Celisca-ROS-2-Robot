# R10.7: flipper servo bench, Isaac against MuJoCo (December 8, 2026)

**Status: measured; the Isaac flipper servo matches MuJoCo off-load.** The
low effort read in the failed Isaac step crossings
([R10.7 round](../r107-isaac-flipper-step-2026-12-07/README.md)) is therefore
not a weak drive in general. It appears only under the stair load.

## Protocol (`flipper_bench.py`, `run_bench.sh`)

**Setup.** `lab_tracked_strong_flippers` (40 Nm servos, kp 80 Nm/rad)
standing on the flat start of `terrain_stairs`, on Isaac and on MuJoCo.

**Commands.** Through `/tracked/flipper_command`, each flipper pair in turn
is sent to +0.8 rad and to −0.8 rad. Each target is held for 6 s of
simulation, then the pair returns to 0.

**Recorded.** At the end of each hold: the measured angles, the hull pitch
and the height by truth. On Isaac, the runtime's track log adds the joint
efforts.

## Results

| Step | Isaac angles (pair) | MuJoCo angles (pair) | Hull pitch / height change |
|---|---|---|---|
| rear −0.8 (pressing down) | −0.690, −0.690 | −0.690, −0.690 | 0 / 0 on both |
| rear +0.8 (lifting) | 0.799, 0.798 | 0.799, 0.799 | 0 / 0 |
| front +0.8 (pressing down) | 0.691, 0.690 | 0.690, 0.690 | 0 / 0 |
| front −0.8 (lifting) | −0.799, −0.798 | −0.799, −0.799 | 0 / 0 |
| rest between steps | within 0.005 rad | within 0.018 rad | — |

**Reading.**

- **Lifting targets.** Both backends reach the target within 0.002 rad.
- **Pressing down.** Both stop at the same 0.690 rad, where the flipper meets
  the floor. The URDF limit is ±0.8 rad.
- **The hold is consistent with the servo law.** 0.11 rad short of the
  target, a kp 80 servo asks for about 8.8 Nm. Isaac reports 7.3–8.1 Nm.
- **Not enough to lift the hull.** About 8 Nm at the flipper's lever cannot
  lift the 277 N hull, so neither backend lifts it.

**What this rules out.** In the failed Isaac step runs, the rear flippers
sat 1.3 rad from their target and read only 2–7 Nm, where the same law
asks for the 40 Nm cap. On the bench, the Isaac drive tracks its targets
and reports the effort the law predicts. The discrepancy is specific to the
loaded riser contact.

## Next

Repeat the stair case with the drive's commanded target and its effort
logged every step, not every 0.5 s. That shows whether the target reaches
the drive while the flipper is back-driven, or whether the solver limits
the drive under that contact.

## Files

- **Protocol.** `flipper_bench.py`, `run_bench.sh`, with `progress.txt`.
- **Results.** `isaac-result.json`, `mujoco-result.json`, and
  `isaac-track-log.txt` (the Isaac runtime's track log, with efforts).
- **Runtime.** Logs are in `robot_lab_runtime/r107-flipper-servo-bench-20261208`;
  hashes are in `runtime-sha256.txt`.
