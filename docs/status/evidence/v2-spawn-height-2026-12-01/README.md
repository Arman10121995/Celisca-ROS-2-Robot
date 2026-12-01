# V2: two warehouse maps made navigable, and the lower spawn checked (December 1, 2026)

**Status: implemented, experimental. Bumperbot's mission passed on
warehouse_demo and bigger_warehouse on all four backends (8/8), and
simple_office's 0.1 m spawn passed on MuJoCo, PyBullet and Isaac (3/3).**
The runs used revision 59a9b01e plus the changes below, goal seed 1, judged
by truth.

## simple_office at the new spawn on the other backends (`other-backends/`)

The Gazebo spawn fix ([round](../v2-gazebo-health-2026-12-01/README.md))
lowered simple_office's spawn from 0.5 to 0.1 m for every backend.

| Backend | Resume A | Goal B |
|---|---|---|
| MuJoCo | 0.111 m | 0.094 m |
| PyBullet | 0.099 m | 0.079 m |
| Isaac | 0.064 m | 0.208 m |

## warehouse_demo and bigger_warehouse

Both worlds also spawned at 0.5 m, but neither could be driven at all.
Their repository grids were placeholders with no free cell, so the mission
stopped with "no passable cells" (`other-backends/*-placeholder-grid.json`).

**Grids.** Each world was generated with
`generate_occupancy_map.py --resolution 0.05 --height 0.04 0.3`, seeded at
the spawn:

| World | Cells | Origin | Free | Occupied |
|---|---|---|---|---|
| warehouse_demo | 186 × 280 | (−7, −4.65) | 51 074 | 336 |
| bigger_warehouse | 442 × 320 | (−8, −11.05) | 139 923 | 786 |

- **First review failed (`grids/*-review-odd-origin.json`).** Both grids
  failed `cell_alignment`, because the origin was half a cell off.
- **Cause.** The generator centres the grid on the world origin, so an odd
  cell count puts the origin between cells. simple_office's 0.1 m grid
  happened to come out even.
- **Fix.** The generator now always produces an even cell count, and the
  reviewer's extent recipe matches it. simple_office's committed grid
  still passes `extent_agreement` under the new rule.
- **Second review: every check passed (`grids/*-review.json`).**
- **Install.** The grids were installed as `map.pgm` / `map.yaml` /
  `map.generation.json`.
  - The installed YAML differs from the generated one only in its image
    name. The reviewer's freshness check fails on that renamed copy, so
    reviews run on the generated grid, as on November 28.

Both spawns are now 0.1 m, applying the simple_office finding; the 0.5 m
drop was not separately measured in these two worlds.

**Missions (`warehouses/`), with the health monitor recording:**

| Backend | warehouse_demo A / B | bigger_warehouse A / B |
|---|---|---|
| Gazebo | 0.089 / 0.224 m | 0.070 / 0.094 m |
| MuJoCo | 0.077 / 0.087 m | 0.012 / 0.025 m |
| PyBullet | 0.051 / 0.134 m | 0.019 / 0.033 m |
| Isaac | 0.077 / 0.117 m | 0.011 / 0.071 m |

- Gazebo's odometry heading error stayed below 0.6° in both worlds.
- **The health monitor scored 1.0 on MuJoCo, PyBullet and Isaac, but
  0.29–0.54 on Gazebo,** where the estimates were within 0.05–0.17 m of
  truth.
  - Gazebo small_house scored 0.87–0.98, so the low Gazebo scores appear
    in the open worlds; the cause is not known.
  - Isaac warehouse_demo published no score.
  - The monitor's threshold holds only where it was calibrated.

## residential_demo

It has no registered nav map (`has_2d_map: false`), and generating one from
its spawn failed: the seed lies inside geometry
(`grids/residential_demo-generation-refused.txt`). It is left as it was.

## Reproduce

```bash
docs/status/evidence/v2-spawn-height-2026-12-01/run_round.sh        # other backends + placeholder-grid attempts
docs/status/evidence/v2-spawn-height-2026-12-01/run_warehouses.sh   # the eight warehouse cells
```

Logs, bags and the generated grids are on SSD under
`robot_lab_runtime/v2-spawn-height-20261201` and
`robot_lab_runtime/v2-placeholder-grids-20261201`, with hashes in
`runtime-sha256.txt`.
