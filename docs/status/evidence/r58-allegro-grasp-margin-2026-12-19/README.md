# R5.8: widening the Allegro bench grasp's tilt margin (December 19, 2026)

**Result: not adopted.** A grasp found offline holds the block much flatter
on PyBullet (3/3, 0.075 rad against the 0.15 limit, was 0.12–0.14), but it
fails on Isaac (0/3). The December 10 grasp, which passes both backends
3/3, stays in `allegro_bench.py`. This round adds measurements, not a
change.

**Correction (December 23, 2026).** The PyBullet runs and the offline
search below carried 2 kg too much: Bullet gives a link without
`<inertial>` a mass of 1 kg, and this bench has two such frames. The Isaac
runs are not affected. The flatter grasp was measured again at the source
mass, 3/3 at a hold tilt of 0.076-0.079 rad:
[source mass round](../r58-hand-source-mass-2026-12-23/README.md). The
numbers below stay as they were measured.

## Offline search ([design/](design/summary.txt))

The December 10 harness (`design/design.py`: bare PyBullet with the lab's
`URDFArticulation` and the spawner's motor rule) reproduces the lab: the
centred block holds at 0.145 rad. It searched five parameters — finger
proximal, finger middle and distal, thumb rotation (12), thumb 13, thumb
14 and 15:

- **Stage 1**, centred block: 243 postures, 26 pass; 119 trip the
  articulation fault (a finger pushed past its source limit).
- **Stage 2**, 15 placements (±6 mm along the fingers, ±3 mm across):

| Grasp | Placements passed | Worst hold tilt |
|---|---|---|
| December 10 (1.57, 0.6; 0.8, 0.6, 1.5) | 6/15 | 0.145 rad |
| fingers 0.4, thumb 0.4/1.2/1.2 (rotation 0.8) | 10/15 | 0.082 rad |
| fingers 0.6, thumb 0.4/1.2/1.2 | 9/15 | 0.076 rad |
| fingers 0.4, December thumb | — (centred 0.134 rad) | |

The flatter hold comes from the thumb change; the fingers alone barely
move the tilt. Every candidate fails with the block 6 mm toward the mount.

## In the lab (same cycle and checks as December 10)

| Run | Grasp | Rise | Hold tilt | Result |
|---|---|---|---|---|
| PyBullet 1–3 | fingers 0.4, thumb 0.4/1.2/1.2 | 49.9–50.0 mm | 0.075–0.076 rad | **passed 3/3** |
| Isaac 1 | same | block fell | 1.57 rad | failed |
| Isaac 2–3 | same | 5.2–5.3 mm | 0.42 rad | failed (block pivots, stays on its post) |
| Isaac probe | fingers 0.6, thumb 0.4/1.2/1.2 | 9.5 mm | 0.51 rad | failed |

On Isaac the middle finger stops at 1.28–1.42 rad instead of 1.57 and the
block tips out of the grasp ([results](results/)). Run scripts:
`run_case.sh`, `run_round.sh` (they reuse the December 10
`allegro_cycle.py`).

## Is Isaac's collision geometry different? ([collision/](collision/))

The LEAP receipt (December 17) explained Isaac-only finger–thumb contact as
"Isaac's collision shapes evidently reach further". Measured at the zero
pose, link by link (Isaac collision prims including instanced meshes,
PyBullet `getAABB`):

- **Allegro:** every box matches within 1.1 mm; the fingertip meshes are
  convex hulls in Isaac that match the 24 mm mesh within about 1 mm, while
  PyBullet's bounds are 4 mm larger per side.
- **LEAP:** Isaac's shapes lie 1–4 mm **inside** PyBullet's bounds on every
  link; nowhere further.
- **PyBullet's padding is mostly in its bounds, not its contacts.** A
  fingertip dropped on the floor rests 1.0 mm above its true surface with
  the default margin and 0.0 mm with margin 0 (`margin_probe.py`).

So the static shapes do not explain the Isaac differences for either hand.
Contact behaviour (solver, contact offsets, self-collision filtering, drive
response) is the remaining suspect; designing on Isaac itself would be
needed. This corrects the LEAP receipt's explanation, not its measurements.

**Correction (2026-12-20).** For the LEAP the suspect was neither: its Isaac thumb push was the grasp driving the
block into the thumb, closed on the block by a probe that was not in the air. Isaac imports the hands without
self-collision ([receipt](../r58-isaac-self-collision-2026-12-20/README.md)). The Allegro was not re-examined.

**Adopted for PyBullet (2026-12-20).** This grasp is now PyBullet's declared Allegro grasp; Isaac keeps the
December grasp. Both passed 3/3 again
([receipt](../r58-isaac-self-collision-2026-12-20/README.md#allegro-a-pybullet-grasp-with-margin)).

## Remaining

The Allegro's PyBullet tilt margin stays 0.12–0.14 rad (limit 0.15). A grasp
designed with Isaac in the loop, or per-backend grasps, would be needed.
