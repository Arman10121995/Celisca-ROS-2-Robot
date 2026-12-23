# R5.8: the URDF bench hands on PyBullet at their source mass (2026-12-23)

**Result: PyBullet had simulated these robots 2-5 kg too heavy. At the source mass every one of them still passes
3/3.** Bullet gives a link without an `<inertial>` a mass of 1 kg. The hands' URDFs have such frames, so earlier
PyBullet rounds ran on heavier robots than declared:

| Robot | Source mass | PyBullet had added | Rounds affected (PyBullet runs only) |
|---|---|---|---|
| `asset_leap_bench` | 6.046 kg | 5 kg | [12-17](../r58-leap-urdf-2026-12-17/README.md), [12-20](../r58-isaac-self-collision-2026-12-20/README.md) |
| `asset_allegro_bench` | 6.274 kg | 2 kg | [12-10](../r58-allegro-urdf-2026-12-10/README.md), [12-19](../r58-allegro-grasp-margin-2026-12-19/README.md), [12-20](../r58-isaac-self-collision-2026-12-20/README.md) |
| `asset_allegro_fer` | 17.356 kg | 3 kg | [12-21](../r58-arm-transport-2026-12-21/README.md) |

The Shadow bench already declared massless frames, and Isaac does not add the mass. The earlier numbers stay in their
receipts, each with a dated correction.

Provisioning now declares `pybullet_explicit_massless_frames` and `pybullet_expected_mass_kg` for every bench hand and
arm (`hand_bench.pybullet_masses`), and the spawner refuses an import whose mass differs. `progress.txt` records the
imported mass of each cycle.

## Results

| Robot | Backend | Result | Grasp shift | Hold tilt (0.15) | Release motion (5 mm) |
|---|---|---|---|---|---|
| LEAP bench, new common grasp | PyBullet | 3/3 | 0.8-0.9 mm | 0.019-0.020 rad | 0.4-0.6 mm |
| LEAP bench, new common grasp | Isaac | 3/3 | 0.8 mm | 0.026-0.027 rad | 0.7-0.8 mm |
| Allegro bench, 12-20 grasp | PyBullet | 3/3 | 4.9-5.0 mm | 0.076-0.079 rad | 1.7-1.8 mm |
| Allegro on the FER, final runner (`allegro_fer-rest-*`) | PyBullet | 3/3 | 4.8-4.9 mm | 0.075-0.076 rad | 1.8-1.9 mm |

- The Allegro's numbers barely changed from the heavier robot. The LEAP's December 17 PyBullet grasp did not survive the
  correction; it was replaced by [one grasp for both backends](../r58-leap-arm-transport-2026-12-23/README.md).
- The Allegro on the FER also placed the block 1.1-1.3 mm from its target after 0.301 m, with a 6 mm set-down offset.
  Its first three cycles (`allegro_fer-1` to `-3`) passed too, on the runner that did not wait for the arm to
  [stand still](../r58-shadow-arm-transport-2026-12-23/README.md#the-arm-was-sampled-while-it-still-swung).
  On Isaac this robot still cannot set the block down (December 21).

## Not only the hands

A scan of the installed PyBullet profiles found the same extra mass in 40 of 135. The worst are the TurtleBot4
Standard (8 links, 5.39 kg source mass) and Lite (8, 3.38 kg). Robots described by the repository's own xacros were not
scanned. This is a separate roadmap item; no result of those robots was changed here.

## Files

`run_case.sh <robot> <simulator> <tag>`, `run_round.sh`, `results/`, `progress.txt`. Run logs:
`/workspace/molar/robot_lab_runtime/r58-hand-source-mass-20261223/`. Every cycle took the physics lock.
