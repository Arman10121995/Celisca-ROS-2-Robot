# Nav2 fetch over uneven ground (December 25, 2026)

**Stretch 3: 3/3 on PyBullet and 3/3 on Isaac in Navigation mode, after one failed round on each.** The robot
picks the block, Nav2 drives it over the 35 mm rise with the block held, and the robot places it on the other
table and withdraws. Before moving, the pick node now asks Nav2 for each path and refuses if the ground under
it is too steep. Status: implemented, experimental.

The map is `mobile_fetch_lab_uneven`, described in the
[Display-mode receipt](../r59-uneven-fetch-2026-12-25/README.md): level at both tables, up to 35 mm high and
3.5 to 4 degrees steep between them.

## Stretch 3

| Run | Whole task | Nav2 loaded leg | AMCL error at the end of that leg | Largest base tilt | Block motion in the jaws (limit 30 mm) | Block from plan |
|---|---|---|---|---|---|---|
| PyBullet 2 | 140 s | 35 s | 54 mm | 3.1 deg | 20.1 mm | 0.1 mm |
| PyBullet 3 | 142 s | 37 s | 44 mm | 3.1 deg | 19.3 mm | 4.9 mm |
| PyBullet 4 | 137 s | 35 s | 35 mm | 3.2 deg | 20.1 mm | 2.3 mm |
| Isaac 2 | 174 s | 49 s | 30 mm | 3.1 deg | 8.4 mm | 0.9 mm |
| Isaac 3 | 175 s | 43 s | 26 mm | 3.1 deg | 7.2 mm | 1.6 mm |
| Isaac 4 | 173 s | 48 s | 45 mm | 3.1 deg | 6.4 mm | 1.2 mm |

**Round 1 failed on both.** Nav2 aborted the loaded leg near the pick table, before the rise, because the
planner found its start inside an obstacle. AMCL was 98 to 185 mm off after the first leg and 130 to 352 mm
off at the abort. The room is almost empty, so few lidar beams return. The flat open lab already had AMCL
settings for that (`laser_model_type: beam`), but they are chosen by map name and this map had none. It now has
`robot_lab_localization/config/robots/asset_hello_stretch3/mobile_fetch_lab_uneven.yaml` with the same values.

## The ground check

- **Before moving**, the node asks `compute_path_to_pose` for the leg to the object and for the loaded leg. It
  sweeps the base circle along each path and refuses on ground steeper than `max_direct_terrain_slope_deg`.
- **While driving**, each new `/plan` is checked. A path over ground that is too steep cancels the goal. This
  part is covered by a unit test only; no run made Nav2 replan onto steep ground.
- The check runs only on maps with a heightmap. It took about 1 s.

To see the refusal in a real run, the Stretch 3 limit was lowered from 4 to 1 degree for one run on each
backend (`limit-1deg`), then restored. Both stopped in about 1 s with the base still at its start: "Not
started: the Nav2 path of carry crosses terrain terrain grade".

TIAGo declares no slope limit. It refused before moving on MuJoCo, PyBullet and Isaac, through the older check
of the directly driven legs: "Not started: No direct route clear of terrain terrain grade".

## Limits

- Nav2 still does not know about the ground. It is refused a steep path; it does not look for a level one.
- Docking at the tables and the object's pose come from the simulator.
- One terrain, one route, one block and one start pose. The Stretch 3 URDF runs on PyBullet and Isaac only.
- The runs used the working tree above `cea15a67`, which included another agent's uncommitted edits to the
  pick node.

## Repeat

    bash docs/status/evidence/r59-uneven-nav2-2026-12-25/run_case.sh asset_hello_stretch3 pybullet 5
    python3 docs/status/evidence/r59-uneven-nav2-2026-12-25/summarize.py
