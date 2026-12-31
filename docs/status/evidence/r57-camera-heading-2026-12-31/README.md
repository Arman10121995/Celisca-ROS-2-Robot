# Cube heading from the overhead camera (December 31, 2026)

**Status: fixed and in the code since January 1, 2027.** All six camera tasks placed 20 of 20 cubes.
The YuMi's camera task on Isaac counts as solved. On Isaac the camera can still misjudge the turn by up to 5.7 degrees.

## What failed

The [YuMi's repeat on Isaac](../r57-yumi-isaac-2026-12-31/README.md) lost one of 20 camera moves:
the cube lay in the right place but was turned 6.2 degrees too far. The gripper was not at fault.
The cube was turned 9.2 degrees, and the camera reported 0.0. The move that failed in the YuMi's
first round had the same cause: 12.8 degrees were reported as 0.0.

`python3 camera_heading.py RECEIPT.json...` compares the camera's heading with simulator truth.
The estimate is weak on every simulator and worst on Isaac. Largest error in degrees, first rounds
of [December 26](../r57-camera-arms-2026-12-26/README.md):

| Arm | MuJoCo | PyBullet | Gazebo | Isaac |
|---|---|---|---|---|
| 2F-85 | 2.0 | 2.4 | 3.0 | 5.5 |
| UMI | 1.8 | 5.8 | 3.3 | 6.0 |
| YuMi | 1.1 | 4.5 | 1.3 | 12.8 |
| 2F-140 | 4.0 | 0.6 (8 moves) | 4.7 | 10.1 |
| Panda | 1.0 (3 moves) | 1.6 | 0.2 (3 moves) | 10.6 (3 moves) |

Most of these moves still passed, because closing the gripper usually turns the cube straight.

## Cause

The 4 cm cube is about 14 pixels wide in the 320 x 240 overhead image. The heading came from the
smallest rectangle around the top face, which rests on a few corner pixels. With so few pixels it
snaps to directions of the pixel grid. A filter that removes speckle also trims the corners.

## Fix

For a square top the heading now comes from all pixels of the face (its fourth moment), including
the border pixels that the filter trims. Position and all acceptance checks are unchanged. Oblong
tops keep the old heading, since the same idea gave no gain there. Measurements of a cube held in
the gripper also keep it.

On 400 drawn cube tops (`heading_check.py`):

| Heading from | Mean error | 95 % below | Largest |
|---|---|---|---|
| Rectangle (before) | 1.00 deg | 3.38 deg | 7.68 deg |
| All pixels (patch) | 0.28 deg | 0.78 deg | 1.78 deg |

These images have perfect edges. The simulators' cameras do not, so the round below decided.

## Round

[run_all.sh](run_all.sh) applies the patch, runs the RGB-D tests and then six camera tasks of
20 moves: the YuMi on Isaac with seeds 1 and 2, the UMI on Isaac and on PyBullet, the 2F-85 on
Gazebo and the 2F-140 on MuJoCo (seed 1 each).

1. The patch stays only if no task with seed 1 places fewer cubes than in its latest round before,
   and the largest camera heading error is smaller in at least four of these five tasks.
2. The YuMi's camera task on Isaac counts as solved only if both seeds place 20 of 20.
3. A camera heading error above 3 degrees is reported as still open, also if the move passed.
4. Every run counts. A placement passes within 10 mm and 5 degrees, as before.

One thing differs from the runs before: the pick-place node now waits for fresh feedback after planning
([reason](../r57-robotiq-mujoco-grip-2026-12-31/README.md)). It does not change the camera estimate or the grip.

## Results (January 1, 2027)

Receipts are in [results](results). Camera error is the largest difference between the camera's
heading and simulator truth over the ten moves planned from the camera.

| Task | Placed before | Placed now | Camera error before | Camera error now | Largest placement error now |
|---|---|---|---|---|---|
| YuMi, Isaac, seed 1 | 19 of 20 | 20 of 20 | 9.2° | 2.5° | 1.6 mm, 1.6° |
| YuMi, Isaac, seed 2 | not run | 20 of 20 | | **5.7°** | 1.9 mm, 1.6° |
| UMI, Isaac | 20 of 20 | 20 of 20 | 6.1° | 2.4° | 1.0 mm, 1.0° |
| UMI, PyBullet | 20 of 20 | 20 of 20 | 5.8° | 0.8° | 0.7 mm, 1.0° |
| 2F-85, Gazebo | 20 of 20 | 20 of 20 | 4.8° | 1.2° | 0.8 mm, 0.0° |
| 2F-140, MuJoCo | 20 of 20 | 20 of 20 | 1.1° | 1.0° | 1.0 mm, 0.0° |

- **Rule 1 is met:** no task placed fewer cubes, and the largest error fell in all five tasks. On
  the 2F-140 the gain is too small to mean much. The patch stays.
- **Rule 2 is met:** both YuMi seeds placed 20 of 20.
- **Rule 3, still open:** two moves of the YuMi's second seed were misjudged by 5.7 and 4.9 degrees.
  Both cubes were placed correctly, because the closing gripper turned them straight. The mean error on
  Isaac is 1.1 to 1.8 degrees, against about 0.3 on the other three simulators. It does not follow
  the cube's angle or place, so Isaac's images are the likely source. That was not examined further.
