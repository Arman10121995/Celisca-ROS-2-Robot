# R5.7: a softer grip for the Robotiq hands on MuJoCo

December 31, 2026. Implemented, experimental. The simulator round is queued.

## Problem

In the [December 26 compound round](../r57-compound-arms-2026-12-26/README.md) the arch crept 9 to 17 mm up the
2F-85's pads during a move. All ten placements still passed. The 2F-140 placed the arch 8 times out of 10; the two
failures were turned 5.34 and 5.68 degrees (limit 5).

## Cause (2F-85)

The task closes the fingers 45 mrad past contact. At the profile's stiffness that asks more torque than the finger
motors have: 3.6 N m against a limit of 2 N m (2F-140: 7.2 against 4). A servo at its limit pushes with constant
force and no longer damps. The grip then shook by about 1 mrad at 5 to 7 Hz, contacts dropped out, and a light part
climbed the pads.

## Change

`mujoco_soft_grip` in the robot profile lowers the finger servos' stiffness (2F-85 from 80 to 40, 2F-140 from 160 to
60) and doubles the pads' contact time constant from 4 to 8 ms. Damping, force limits, friction and the task's
squeeze stay the same. Other robots and simulators are not affected.

## Check of the hand alone

[grip_probe.py](grip_probe.py) loads the whole arm with the installed profile, closes the hand on a part, releases
the part and swings the shoulder by 0.15 rad and back. The arch and the offset part are held at 12 heights, the cube
and the box at 5. Largest movement along the pads ([output](grip-probe.txt)):

| Hand | Part | Before [mm] | After [mm] | Force per pad after [N] |
|---|---|---|---|---|
| 2F-85 | arch | 1.67 | 0.53 | 34–52 |
| 2F-85 | offset part | 1.82 | 0.10 | 33–52 |
| 2F-85 | cube | 0.11 | 0.17 | 56–58 |
| 2F-140 | arch | 0.00 | 0.00 | 51 |
| 2F-140 | offset part | 0.00 | 0.01 | 51 |
| 2F-140 | cube | 0.11 | 0.19 | 61–66 |
| 2F-140 | box, 200 g | 0.24 | 0.34 | 76 |

- The 2F-85's creep is 3 to 18 times smaller, but not zero for the arch.
- The probe does **not** reproduce the 2F-140's failures: nothing creeps there before the change either. Its servos
  saturate the same way, so it gets the same change, but only the round can show whether that helps.
- The creep in the simulator (9 to 17 mm) is larger than in the probe, so the probe shows the direction, not the size.
- The cube and the box settle 0.05 to 0.1 mm more, because the pads are softer.

## Round

[run_all.sh](run_all.sh) repeats nine cases on MuJoCo in Display mode with seed 1, the seed of the earlier rounds.

Rules, set before the round:

- A placement passes at up to 10 mm and 5 degrees. A case passes at 10/10, the camera case at 20/20.
- The setting stays for a hand only if no case places fewer parts than before.
- For the 2F-140 it stays only if the arch also improves on 8/10. Otherwise its key is removed.
- For the 2F-85 the arch's movement in the hand during a carry must also be smaller than before.

| Case | 2F-85 before | 2F-140 before |
|---|---|---|
| arch | 10/10 | 8/10 |
| offset part | 10/10 | 10/10 |
| cube | 10/10 | 10/10 |
| box | too wide | 10/10 |
| cube with camera | 20/20 | 20/20 |

Results: pending.
