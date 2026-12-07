# V9: walking on generated terrain, three legged robots (December 7, 2026)

**Status: implemented, experimental. After a spawn fix, the A1, Go2 and G1
walking policies reached 23 of 24 straight 8 m lines across
`generated_hills` on their backends. Before the fix the same lines reached
9 of 24, because every backend lifted a robot clear of z=0 only and the
terrain's spawn pad is 0.95 m high.**

This round uses the [driving protocol](../v9-terrain-drive-2026-12-07/README.md)
with the legged policy robots.

## Protocol

- **Lines.** The same as the driving round: `generated_hills`, spawn pad at
  (0, 0). Each robot holds 0.3 m/s forward for 8 m on headings 0°, 90°, 225°
  and 315° (steepest grades about 21°, 35°, 10° and 13°), with at most 68 s
  of simulation. A 5 m flat baseline runs on `nav_empty`.
- **Mode.** `mode:=slam`, because the policies walk only in loc/slam modes;
  display mode leaves the robot standing (`terrain_drive_probe.py --mode`).
- **Command.** `/cmd_vel`, open loop. Nothing corrects heading.
- **Cells.** Each robot runs on the backends where its policy walks:
  - `unitree_a1` on MuJoCo and Isaac;
  - `unitree_go2` on MuJoCo, Isaac and Gazebo;
  - `unitree_g1_29dof` on MuJoCo and Isaac.
- **Reached.** Truth is at least 7.6 m (straight-line distance) from the
  start within 68 s.

## The spawn bug

The first round (`buried/`) reached 9 of 24 terrain lines, but all 7 flat
baselines passed. Start offsets (trunk height above the surface after
settling) were far below the flat values:

- G1 on Isaac started with its pelvis 0.18 m **below** the surface.
- A1 on MuJoCo at 315° rolled 180° while settling. The same heading on flat
  ground walked (`diag/` in the buried runtime folder).

The cause was the spawn height:

- The map profile spawns 0.1 m above the pad (z 1.049 on a 0.949 m pad).
- `clear_spawn_z` and the MuJoCo and PyBullet spawners raise a robot until
  its lowest rest-pose collision point clears **z=0**. A trunk-rooted
  quadruped or humanoid has its feet 0.3–0.8 m below the root. At z 1.049
  its feet were therefore already inside the hill.
- Wheeled robots were not affected: they are rooted at the footprint, so
  their start offset matched flat ground in the driving round.

**Fix** (`simulated_robot.launch.py`, `terrain_generator.py`):

- The launch has a new `spawn_ground_z` argument. Its default, `auto`, takes
  the map profile's `spawn.ground_z`.
- Generated terrain now writes `ground_z` from the manifest's
  `elevation.spawn_m`. Flat maps have no `ground_z`, so it is 0 as before.
- The clearance is computed relative to that ground on every backend (A1:
  1.049 → 1.351).
- Tests: `test_spawn_ground_clearance.py` and the terrain-generator profile
  test.

After the fix, every start offset matched its flat baseline within 3 mm, except Go2 on Gazebo (within 19 mm).

## Results

| Robot | MuJoCo | Isaac | Gazebo | Flat 5 m | Before the fix |
|---|---|---|---|---|---|
| A1 | 4/4 | 4/4 | — | 2/2 | 3/8 |
| Go2 | 4/4 | 4/4 | 4/4 | 3/3 | 4/12 (Gazebo only) |
| G1 | 4/4 | 3/4 | — | 2/2 | 2/8 |

- **Speed** on terrain against flat:
  - A1: 0.22–0.28 m/s (flat 0.26–0.28);
  - Go2: 0.24–0.30 m/s (flat 0.26–0.30);
  - G1: 0.26–0.31 m/s (flat 0.27–0.28).

  The slowest lines were the 35° heading on MuJoCo.
- **Trunk height** above the surface, as deviation from the settled start offset, stayed at the flat level:
  - A1: 20–42 mm RMS (flat 22–39);
  - Go2: 7–25 mm (flat 17–21);
  - G1: 12–20 mm (flat 12–13).
- **Pitch against the grade.**
  - The quadrupeds' trunks followed the grade within 1.4–4.5° RMS. On the
    35° heading their trunks pitched up to 22–25°.
  - G1 stays upright: its maximum pitch was 1.7–7.6°. Its "against grade"
    figure (4.8–12.1° RMS) therefore measures the grade, not a contact
    error.
- **The one miss: G1 on Isaac, 35° heading.**
  - It fell between 1.8 and 2.3 m along the line, where the grade rises
    from about 20° to 32° (pitch 82°, roll 92°), and stayed down until the
    68 s limit.
  - G1 on MuJoCo passed the same line, at 12.1° pitch against grade and
    17° peak roll.

### Heading drift

The lines are open loop, so heading drift shows in the off-line distance.
"Reached" is the distance from the start, so a robot that turned still
crossed hills, but not the planned line.

- **Go2 on MuJoCo** turned 35–100° on terrain, and 52° on flat ground. It
  reached 8 m only 4.8–7.0 m along the line. This is the MuJoCo Go2 policy's
  own yaw drift.
- **A1** turned 58–78° on the 0° and 315° lines on both backends, against
  6–16° on flat ground. Its drift does depend on the terrain.
- **Go2 on Isaac** stayed within 1.0 m of the line on all four lines; on
  Gazebo it ended 0.03–2.6 m off.

### The buried round, for reference

The first round's reports are kept in `buried/`, unchanged except for path
rewriting.

- **Go2 on Gazebo** walked all four lines from a buried start. It settled
  with its trunk 0.17–0.19 m lower than on flat ground, then its height
  deviated 0.18–0.19 m RMS from that start: it climbed out of the heightmap
  while walking.
- **Go2 on MuJoCo and Isaac** stayed in place or tipped over (0/8).
- **G1 on Isaac** reached 2/4 with its pelvis 0.18 m below the surface.

These are not contact results, and they are kept to show the failure.

## Limits

- **One world, four lines, one seed.** The lines are open loop with no
  heading control.
- **No PyBullet cells.** The policies do not walk on PyBullet in this
  adapter. Only Go2 walks on Gazebo.
- **Map spawn only.** `ground_z` comes from the map profile, so it applies
  at the map's spawn. A `spawn_x`/`spawn_y` override elsewhere on a terrain
  needs an explicit `spawn_ground_z`.
- **Height scan.** The A1 policy observes a MuJoCo height scan. These runs
  predate a fix made the same day: a scan ray that met a foot within 2 cm of
  the floor restarted under the floor and read −1000 m. The ray now restarts
  just below the hit with that body excluded. Rerun with the fix
  (`scanfix/`): A1 on MuJoCo again 4/4 and flat 1/1, speeds within
  0.002 m/s and trunk height within 1 mm of the first run; heading drift on
  the 0° line 45° (was 61°).
- **Not measured.** Contact forces, and slopes steeper than the 35° line.
  Flight is a [separate round](../v9-terrain-flight-2026-12-07/README.md).

## Reproduce

```bash
docs/status/evidence/v9-terrain-walk-2026-12-07/run_round.sh
```

Reports: `<robot>.json` (`drives`, each with its 0.5 m profile). Logs are on
the SSD under `robot_lab_runtime/v9-terrain-walk-20261207` and
`robot_lab_runtime/v9-terrain-walk-20261207-buried`. Their hashes are in
`runtime-sha256.txt`.
