# V2: Bumperbot mission on three more maps (November 28, 2026)

**Status: implemented, experimental.** On the final setup, 10 of 12 cells
passed:

| Map | Result |
|---|---|
| nav_warehouse | 4/4 |
| small_house | 3/4 |
| simple_office | 3/4, after two fixes |

The mission is `scripts/sim_nav_mission.sh` with seed 1. It runs a detour,
a cancel, a resume to goal A and a near-obstacle goal B. All cells score
against simulator truth.

## Results

| Map | Gazebo | MuJoCo | PyBullet | Isaac |
|---|---|---|---|---|
| nav_warehouse | pass (0.084 / 0.118 m) | pass (0.044 / 0.116) | pass (0.049 / 0.119) | pass (0.122 / 0.086) |
| small_house | **fail**: goal B reached at 0.081 m, final turn did not settle | pass (0.033 / 0.094) | pass (0.056 / 0.043) | pass (0.045 / 0.067) |
| simple_office, final | **fail**: AMCL drifted, resume A 4.9 m off in truth (0.03 m in the estimate) | pass (0.232 / 0.141) | pass (0.077 / 0.071) | pass (0.183 / 0.102) |

Each pass shows the truth error at resume A / goal B. Reports are in this
folder; the simple_office ones are under `final/`.

## simple_office: three rounds

1. **Placeholder grid (`before-map-fix/`): 0/4.** The repo map was a
   100 × 100 placeholder with no free cell. Every backend failed before it
   started navigating ("no passable cells" / "start outside the map").
2. **Generated 0.3 m grid: 0/4.**
   - The occupancy generator and reviewer now search the shared
     `robot_lab_models` set. That set holds the four AWS furniture
     models the world includes.
   - PyBullet and Isaac never drove forward. MuJoCo stopped against a
     5.6 cm floor board that was missing from the map. Gazebo lost
     localization.
3. **Final setup (`final/`): 3/4.** Both fixes below are applied.

### Fix 1: world planes as a slab under the surface

PyBullet and Isaac built a world `<plane>` as a 1 cm box centred on the
plane, so the floor sat 5 mm high. Bumperbot's rear caster is a sphere of
5 mm radius, and it touched both faces of the box. A contact dump showed
the bottom face pushing the caster down at 9.5 kN (`diag/drive_dbg*.json`).
The robot pivoted but did not translate (`diag/pybullet_drive_simple_office.json`,
0.03 m on a 0.4 m/s straight).

The fault looked like the furniture at first:
- Removing the desk, the board or the ground plane changed the outcome
  (`diag/drive_no_*.json`).
- A standalone PyBullet scene with the same shapes drove normally, both with
  Husky and with the Bumperbot URDF.
- The `empty` world, which has the same plane, drove normally.

The furniture only changed Bullet's contact ordering.

The plane is now a 0.1 m slab whose top face is the plane
(`PLANE_SLAB_THICKNESS_M` in both spawners; test
`src/robot_lab_pybullet/test/test_plane_slab.py`). After the fix:
- The simple_office drive check moves on PyBullet and Isaac.
- The `empty` world is unchanged (`diag/fixed_*`).
- The 0.3 m-grid mission passes on both (`after-slab-fix/`).

### Fix 2: a two-slice grid

The board is 5.6 cm tall. It lies below the 0.3 m slice, and also below
the lidar. `generate_occupancy_map.py --height` and
`review_occupancy_maps.py --height` now accept several heights and use the
union of the slices. A single low slice would drop table tops.

simple_office is generated at 0.04 m and 0.3 m. The resulting 84 × 76 grid
at 0.1 m has 113 occupied cells, up from 72, and includes the board
outline. The review passes with no warnings
(`simple-office-map-review.json`; sidecar
`src/robot_lab_maps/maps/simple_office/maps/map.generation.json`).

## Open

- **Gazebo simple_office.** The world has no walls, only four pieces of
  furniture on an open floor, so the lidar has little to localize
  against. Nav2 reported success at resume A while the robot was 4.9 m
  away in truth.
  - The world is left unchanged because other evidence uses it.
  - An open room is a fair stress case for AMCL.
- **Gazebo small_house.** At goal B (0.053 m in the estimate, inside the
  0.07 m tolerance), the RPP turn to the final heading passed the
  heading at least twice in truth without the goal being accepted. The
  progress checker then aborted. After that, Nav2's spin and back-up
  recoveries ran.
  - The bag shows odom→base at 33 Hz with yaw steps of at most 0.04 rad, and
    map→odom corrections under 0.016 rad. Slow TF does not explain it.
  - The controller's internal heading target was not recorded. That is
    the next diagnostic.
  - **A rerun with plans and commands bagged failed differently**
    (`small-house-diag/`). Goal B aborted after 22.9 s, 1.88 m short at
    (2.29, −1.09). RPP logged "collision ahead" 15 times, then
    "Controller patience exceeded".
  - A third run, with the costmaps, scan and plans bagged, passed
    (0.032 / 0.063 m; goal B took 111 s;
    `small-house-diag/gazebo_bumperbot_small_house-costmaps.json`).
  - Gazebo small_house is 1/3 with two different failure modes. That is a
    reliability problem, not one fixed fault. The passing bag is the
    reference for comparing the next failure.

## Reproduce

```bash
docs/status/evidence/v2-more-maps-2026-11-28/run_round.sh               # 12 cells; skips existing outputs
docs/status/evidence/v2-more-maps-2026-11-28/run_simple_office_final.sh # simple_office, final setup
```

Logs, bags and traces are on SSD under
`robot_lab_runtime/v2-more-maps-20261128`. Their hashes are in
`runtime-sha256.txt`. `progress.txt` lists the first round and the 0.3 m
rerun; the rerun's lines for skipped cells repeat exit 0 from the skip
test. `progress-final.txt` lists the final round.
