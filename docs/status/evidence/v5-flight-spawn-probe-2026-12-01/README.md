# V5: a generic X500 spawn-height probe (December 1, 2026)

**Status: implemented, experimental. All 33 worlds the registry offers to
aerial robots pass.** The small_warehouse fault of November 28 was found by
a failed flight: the X500 spawned with its landing gear 34 mm inside the
GroundB floor and never lifted. `scripts/probe_flight_spawns.py` now
checks every world for that class of fault without flying.

## How it works

- **Spawn.** The probe resolves the X500 spawn as the launch does:
  `flight_spawn` x/y/z when present, otherwise the map spawn's x/y at
  z = 0. The feet start 13 mm above the spawn, because base_link is
  aligned 0.24 m above it and the feet sit 0.227 m below base_link.
- **Takeoff pad.** When `flight_spawn` names a pad, the probe adds it,
  because `px4_sitl_runtime` adds that box to the world it launches.
- **Ray casts.** `aerial_takeoff.spawn_support` casts vertical rays under
  the centre and the four feet (±0.12 m). It uses the static collision
  scene that the takeoff check uses.
  - Boxes, planes, spheres and cylinders are intersected analytically.
  - Watertight meshes count as solids, and open meshes as sheets.
  - A heightfield counts as solid below its surface.
- **Fail conditions:**
  - geometry inside the takeoff check's unswept 5 cm support band above
    the feet (`embedded`);
  - a foot with nothing beneath it (`unsupported`);
  - every foot more than the band above its support (`floating`).
- **Scope.** Only worlds whose registry entry lists `aerial` are judged.
  The other 23 (marine, amphibious, arm, gait and fleet worlds) are
  recorded as `not_aerial`.

Tests: `src/robot_lab_utils/test/test_spawn_support.py` covers a floor, a
raised floor, floating and missing support, a table overhead and a
heightfield above the spawn.

## Results (`probe.json`, `probe.log`)

| Verdict | Worlds |
|---|---|
| pass | 33 (every aerial world) |
| fail | 0 |
| not judged (`not_aerial`) | 23 |

- 32 aerial worlds have their feet 13 mm above a floor at z = 0, or on
  their `flight_spawn` surface (residential_demo, terrain_stairs).
- small_warehouse stands 18.8 mm above GroundB's top face, on its
  November 28 `flight_spawn`.
- terrain_heightfield stands on its 1.72 m pad.

The probe also reproduces the original fault. With the pre-fix
small_warehouse spawn (z = 0), it reports `embedded`: GroundB's top face
at 0.0342 m, inside the band above the feet.

Two of its own errors were fixed during this round:
- The first version treated a heightfield as a thin sheet, so
  terrain_heightfield read as a 0.29 m float.
- It also omitted the runtime pad.

The probe checks static geometry only. Flights remain the qualification.

## Reproduce

```bash
source scripts/ssd_env.sh && source install/setup.bash
python3 scripts/probe_flight_spawns.py --output probe.json [map ...]
```
