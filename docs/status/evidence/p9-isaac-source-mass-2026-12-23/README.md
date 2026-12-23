# P9: Isaac robots at the mass their description authors (December 23, 2026)

**Status: implemented; before and after measured; six missions pass.**
17 of 98 robot profiles were heavier on Isaac than their description says, ANYmal by 40 kg. All 17 now match within 5 g.
ANYmal did not walk on Isaac before and walks now. The A1, Go2 and B2 keep the verdicts they had: the A1 and B2 pass
their walk screens and the Go2 still fails its turn in place.

## What was wrong

Isaac's importer makes a body of every link and writes no mass where the description has no `<inertial>`. PhysX then
picks one: the colliders' volume at 1000 kg/m³, or 1 kg without a collider. Descriptions leave the inertial out on
fixed covers, sensor mounts and empty base links on purpose.

## What changed

The spawner now gives such a link 1e-4 kg before the import (`urdf_inertia.isaac_source_mass`), if it is fixed to
another link or is a root that carries one. It is not zero because PhysX reads an authored zero as "no mass given". A
movable link without an inertial keeps PhysX's choice, and so does a robot of one link.

## Scan

[`scripts/isaac_mass_scan.py`](../../../../scripts/isaac_mass_scan.py) imports each profile and reads the masses back
from PhysX ([before](scan_before.json), [after](scan_after.json)).

| Robot | Source, kg | Before, kg |
|---|---|---|
| ANYmal | 30.42 | 70.61 |
| Kinova Jaco 2 | 4.84 | 6.84 |
| Unitree A1 | 12.78 | 14.45 |
| oomwoo | 3.58 | 4.70 |
| Ackermann, rear-steer and anti-Ackermann cars | 4.52 | 5.52 |
| Unitree Aliengo, B1, B2, B2W, Go1, Go2, G1, H1-2 | 13.1 to 78.3 | 1.00 more each |
| Unitree Go2W | 19.52 | 19.71 |
| UR5 with gripper | 20.99 | 21.01 |

Not matched:

- **KUKA iiwa**, 23.63 kg against 17.5: its base link authors a mass of zero, which PhysX replaces with 6.13 kg.
- **TIAGo**, 0.26 kg light: the imported robot has no `base_cover_link`.
- **`quadrotor_sitl`** could not be measured; the scan finds no articulation in it.

## Before and after

Same build; "before" switches the change off through [invented_mass](invented_mass/sitecustomize.py). One run each
([round 1](results/round1)).

ANYmal, policy `anymal_walk_r2`:

| Command | Before | After |
|---|---|---|
| Forward 0.4 m/s | 0.032 | 0.312 |
| Arcs, yaw ±0.5 rad/s | 0, 0 | 0.474, −0.525 |
| Reverse −0.3 m/s | 0 | −0.151 |
| Turn in place 1.0 rad/s | 0 | 0.936 |
| Sideways | 0 | 0.321 m/s |
| Drift after Stop | 0 | 0.088 m/s |

It still reverses at half the asked speed and creeps after Stop.

Walk screens, share of the commanded motion (limit 0.70):

| Robot | Forward | Turn in place | Verdict, both |
|---|---|---|---|
| Unitree A1 | 0.878 → 0.894 | 0.979 → 0.944 | pass |
| Unitree Go2 | 0.950 → 0.941 | 0.098 → 0.102 | fail, turn |
| Unitree B2 | 0.710 → 0.737 | 1.001 → 1.001 | pass |

The Go2W holds its speed better in arcs (0.141 → 0.212 and 0.180 → 0.222 m/s of 0.4) and stays slow. oomwoo and the
three cars drive as before. The Kinova passes its arm check both times.

## Missions at the source mass

One run each, all passed ([results](results/missions)).

| Mission | Result |
|---|---|
| Vacuum, `rooms_office` | 95.4 % covered, 401.7 s |
| Vacuum, `spot` | 90.6 % covered, 218.1 s |
| Vacuum, `zone_keepout` | 99.5 % covered, 424.7 s |
| Unitree A1, `nav_obstacle` | 11.6 m walked |
| Unitree Go2, `nav_obstacle` | 16.0 m walked |
| Unitree B2, `nav_obstacle` | 11.9 m walked |

## Files

- `run_round.sh`, `run_missions.sh`, `results/`.
- Logs: `/workspace/molar/robot_lab_runtime/p9-isaac-mass-20261223/`.

Simulation only; no physical qualification.
