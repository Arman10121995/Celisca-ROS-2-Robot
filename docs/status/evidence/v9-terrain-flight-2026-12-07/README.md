# V9: flight over generated terrain, PX4 on Gazebo and MuJoCo (December 7, 2026)

**Status: implemented, experimental (`scripts/terrain_flight_probe.py`).**

| Terrain | Gazebo X500 | MuJoCo Iris |
|---|---|---|
| `generated_hills`, direct lines | 4/4 | 4/4 |
| `generated_flight_ridges`, routes over a ridge | 4/4 | 3/4 (one landing flipped on an 18° slope) |

- **Planner fix.** Before the fix, the aerial planner could not plan over a
  ridge within its 25 s budget. Its heightmap clearance cost 7 ms per sample,
  and one route took 550 s offline.
- **Spawn fix.** The drone is now placed on the terrain's raised spawn pad
  instead of at z=0.

## Protocol

Each flight is one launch in `mode:=flight`. The terrain's spawn pad is at
(0, 0). The steps:

1. **Takeoff.** The Flight takeoff check runs, then takeoff. The gate is used
   as in the GUI; nothing bypasses it.
2. **Route.** A planned, executed route to the goal (`/px4/plan_goal`, then
   `plan_execute`).
3. **Landing.** `land` on the hillside under the goal.

Simulator truth (`/px4/odometry_truth`) is compared with the generated
surface:

- the lowest body height above the surface in the air;
- the hover distance from the goal;
- after landing: the body height above the surface, against the pad value,
  and the tilt against the landing site's grade.

A flight passes when:

- the landing is confirmed;
- the body never touched the terrain;
- the tilt after landing is under 20° on each axis (`UPRIGHT_DEG`).

The last condition was added after the ridge round. PX4 also reports a
flipped vehicle as landed. It was applied to the recorded fields of every
report (`pass_rule_note`).

### Vehicles

- Gazebo: `px4_x500`, PX4 SITL with Gazebo Harmonic.
- MuJoCo: `px4_iris`, the same PX4 build on the MuJoCo plant
  (`--plant mujoco`).

### Rounds

| Round | Terrain | Headings | Route |
|---|---|---|---|
| Direct lines | `generated_hills` (2 m relief, 0.95 m pad) | 0°, 90°, 225°, 315° | Goal 8 m out at 1.5 m above the terrain there |
| Over a ridge | `generated_flight_ridges` (made for this round: seed 7, 6 m relief, 10 m minimum wavelength, 2.4 m pad) | 200°, 205°, 225°, 230° | First 2 m out, then 15 m out, both 1.2 m above the terrain |

- **Ridge headings.** A low straight segment would cut into the one ridge by
  0.97–1.47 m (`straight_intrusion_m`). These four headings are the only
  lines on this terrain where it does, so they cross the same ridge.
- **No ridges in `generated_hills`.** A drone at 1 m above the ground could
  fly straight anywhere on it.
- **Manifest.** The ridge terrain's manifest is in
  `generated_flight_ridges-manifest.json`. `terrain_generator --check`
  regenerates it identically from those inputs.

## Results

### Direct lines on `generated_hills`: 8/8

- **Route.** Every route was the direct checked segment, flown at about
  4.2 m (the takeoff altitude). The terrain never comes near it, so this
  round tests takeoff from the raised pad and landing on slopes, not terrain
  avoidance.
- **Hover.** 0.011–0.163 m from the goal.
- **Landing.**

  | Measure | Gazebo | MuJoCo |
  |---|---|---|
  | Landing slopes | 4.9–16.2° | 5.1–15.9° |
  | Tilt against the slope | at most 0.6° | at most 0.6°, one at 2.3° |
  | Body height above the surface | 0.225–0.237 m (pad 0.227) | 0.233–0.243 m (pad 0.240) |

### Over a ridge on `generated_flight_ridges`: 7/8

- **Route.** Every second leg needed a real route: 4–6 waypoints, peaking at
  5.6–6.5 m, with a flown path of 15.4–16.8 m. The lowest body height above
  the terrain in the air was 0.75–0.81 m. The planner keeps a 0.7 m sphere
  clear.
- **Hover.** 0.005–0.066 m from the goal.
- **Landing.** Gazebo landed upright on all four sites (8.7–17.2° slopes,
  tilt against the slope at most 4.0°). MuJoCo landed upright on three
  (8.7–14.0°, at most 2.6°).
- **The miss: MuJoCo, 205°.**
  - The Iris touched down on the steepest site of the round, about 18°.
  - It then slid 1.1 m downhill and rolled over (roll −175°). PX4 still
    reported it landed.
  - The Gazebo X500 landed upright on the same line, on a 17.2° slope.
  - One flight cannot separate the vehicles (gear, mass, controller tuning)
    from the backends' contact.

### Rounds kept as evidence

- **`refused-0.8m/`: 0/8.** The first ridge round flew at 0.8 m above the
  terrain. The planner refused every first leg: "Start or goal is inside the
  spherical collision-clearance envelope". On these slopes the surface is
  nearer than the 0.7 m sphere, so refusing was correct, and nothing flew.
- **`deadline-1.2m/`: 0/8.** At 1.2 m every first leg flew. Every leg over
  the ridge then ended with "Aerial planning deadline/cancellation".
  - Offline, the same plan found a route (970 nodes) in 550 s.
  - Each heightmap clearance was a trimesh nearest-point query plus a ray,
    about 7 ms.

## Planner fix (`robot_lab_utils/aerial_planning.py`)

Heightmaps now use `HeightfieldGrid`, built from the planner's own grid.
- **Near the surface.** Within 1.5 m of the surface it measures only the
  triangles in that window, exactly. Its sign is from the grid's own
  triangles: negative below the surface.
- **Higher up.** A precomputed maximum height within 1.5 m and 3 m
  horizontally gives a lower bound in microseconds. Clearance is a distance
  lower bound everywhere the planner, the takeoff check and the marine
  rangers use it.
- **Checks.**
  - Against the old trimesh measure on 8,000 random points on both terrains,
    it was exact below 1.5 m (error 3e-9), had the right sign below the
    surface, and never exceeded the true distance.
  - New tests: `test_aerial_heightfield_clearance.py`.
- **Segment checks** now accept the rest of a segment once it lies within
  the free ball around the current sample. Distance is 1-Lipschitz, so this
  is exact. Clearances are cached per scene, capped at 200,000 entries.
- **Timing.** The four ridge plans now take 11–19 s offline (was 550 s).
  Live, all eight planned within the unchanged 25 s budget. The margin is
  under 2× on this Jetson, so a longer route over rougher terrain may still
  time out.

## Other changes

- **Drone spawn height.** `simulated_robot.launch.py` now places the drone's
  gear at the map's `spawn.ground_z` when it spawns at the map's spawn.
  Before, it was 0, under the 0.95 m and 2.4 m pads.
- **Probe shutdown.** The probe interrupts only the `ros2 launch` process.
  Interrupting its whole process group as well interrupted the flight
  runtime's own cleanup. Four processes then outlived the first smoke run;
  none outlived any flight after the change.

## Limits

- **Coverage.** One seed per terrain. The ridge lines all cross one ridge.
- **Planning time.** Measured only offline; the planner did not record it
  live.
- **Backends.** No PyBullet or Isaac flight backend in this adapter.
- **Not measured.** Wind, terrain-following altitude holds, and contact
  forces at touchdown.

## Reproduce

```bash
docs/status/evidence/v9-terrain-flight-2026-12-07/run_round.sh    # generated_hills
python3 -m robot_lab_utils.terrain_generator generated_flight_ridges --seed 7 --relief-m 6 \
  --min-wavelength-m 10 --smoothness 3 --roughness 0.3
docs/status/evidence/v9-terrain-flight-2026-12-07/run_ridges.sh   # over the ridge
```

Reports:
- `px4_x500-gazebo.json` and `px4_iris-mujoco.json`: direct lines.
- `ridges-*.json`: ridge flights. Each flight has its phases, its truth
  trace (`t, x, y, z`) and the planned route's waypoint counts.

Launch logs are under `robot_lab_runtime/v9-terrain-flight-20261207`; their
hashes are in `runtime-sha256.txt`.
