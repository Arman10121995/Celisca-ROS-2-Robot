# Fetch over uneven ground (December 25, 2026)

**Stretch 3: 4/4 on PyBullet and 4/4 on Isaac. TIAGo: 0/3, it cannot cross this ground and now refuses it
before moving.** The robot picks the block, drives about 3 m over uneven ground with it, places it on the
other table and withdraws. Display mode, direct drive, simulator poses. Status: implemented, experimental.

## The ground

`mobile_fetch_lab_uneven` is `mobile_fetch_lab` with the drop table 2 m further back and a heightmap for a
floor. It is level at both tables and rises and falls by up to 35 mm between y = 0.7 and 2.5 m. The steepest
grade is between 3.5 and 4 degrees. `scripts/generate_mobile_fetch_lab_uneven.py` generates it.

## Stretch 3

| Run | Carry | Block motion in the jaws (limit 30 mm) | Largest base tilt | Block from plan |
|---|---|---|---|---|
| PyBullet 1 | 55 s | 15.8 mm | 3.0 deg | 4.7 mm |
| PyBullet 2 | 56 s | 15.9 mm | 3.0 deg | 4.6 mm |
| PyBullet 3 | 56 s | 15.9 mm | 3.0 deg | 2.9 mm |
| PyBullet 4 | 56 s | 15.8 mm | 3.0 deg | 4.5 mm |
| Isaac 1 | 71 s | 7.2 mm | 3.0 deg | 1.3 mm |
| Isaac 2 | 70 s | 7.1 mm | 3.0 deg | 2.0 mm |
| Isaac 3 | 69 s | 7.2 mm | 3.0 deg | 1.3 mm |
| Isaac 4 | 72 s | 6.9 mm | 3.0 deg | 1.8 mm |

On the flat lab the same block motion is 13.6 mm (PyBullet) and 7.3 mm (Isaac), so the uneven ground adds
little. Run 4 used the final pick node, with the early route check below.

## TIAGo

With the same 4 degree limit, TIAGo picked the block and then stopped at the foot of the rise on MuJoCo,
PyBullet and Isaac, until the 240 s drive limit ended the task. The base stood at y = 0.59 to 0.80 m. The
block stayed in the hand. The likely cause is that the front casters climb first and take the load off the
drive wheels, which have no suspension in this model. Wheel contact was not recorded, so this is not proven.

TIAGo therefore declares no slope limit, which means level ground only.

## What changed

- **Carry check.** It compared the block's position in a base frame that only knew heading. A 3 degree tilt
  then looked like the block moving. Recomputed from these traces, the old check would have read 38 to 48 mm
  in all eight Stretch runs and failed them. It now uses the full base orientation.
- **Early refusal.** The loaded route's ground is now checked before the pick. The first refusal run
  (`refusal`) still picked the block and then stopped holding it; with the check, TIAGo reports
  "Not started: No direct route clear of terrain terrain grade" on all three simulators (`refusal2`).
- **Slope limit.** Stretch 3 declares `max_direct_terrain_slope_deg: 4.0`.
- **Terrain cache.** PyBullet and Isaac now key their converted terrain by the picture's content. Before,
  regenerating a terrain under the same name kept the old surface.

Flat fetches still pass once each: Stretch 3 on PyBullet and Isaac, TIAGo on MuJoCo.

## Limits

- One terrain, one route, one block and one start pose. The grade was not raised to find where Stretch 3 fails.
- Nav2 does not know about the ground. In Navigation mode the leg it drives is not checked for slope.
- The Stretch 3 URDF runs on PyBullet and Isaac only. Gazebo was not run.
- The runs used the working tree above `0b03d4b7`, which included another agent's uncommitted edits to the
  pick node.

## Repeat

    bash docs/status/evidence/r59-uneven-fetch-2026-12-25/run_case.sh asset_hello_stretch3 pybullet 5
    python3 docs/status/evidence/r59-uneven-fetch-2026-12-25/summarize.py
