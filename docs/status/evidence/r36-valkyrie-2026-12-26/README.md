# NASA Valkyrie: joint control of the complete robot (R3.6, 2026-12-26)

**State: implemented, experimental. All 58 joints passed on MuJoCo, PyBullet and
Isaac. MuJoCo passed on the repeat of December 27, after a fix.**

`asset_val_description_valkyrie_sim` could only be displayed. It now has lab
servos on its 58 limited joints: torso, neck, arms, hands and legs.

- **It hangs.** No walking or balance controller exists for this model, so
  the pelvis is fixed 1.4 m above the floor, as on a gantry. The soles are
  0.23 m clear of the floor. The legs move in the air; this is not walking.
- **Servo limits.** Effort and range come from the source URDF. Gains and the
  0.35 rad/s speed cap follow the shared lab-servo rule.
- **Free joint.** The head lidar's spin joint has no limits in the source. It
  gets no servo and turns freely.
- **Other Valkyrie models.** Revisions A to D, the angled-leg, Gazebo-sync and
  reduced-mass models stay display-only.

## Static loads

`python3 static_loads.py` computes the gravity load on every joint at zero and
over 1500 random poses.

| Joint | Worst load | Limit | Share |
| --- | --- | --- | --- |
| Torso pitch | 153 N·m | 150 N·m | 102 % |
| Lower neck pitch | 19 N·m | 26 N·m | 72 % |
| Torso roll | 86 N·m | 150 N·m | 57 % |
| Hip pitch, the next highest | 79 N·m | 350 N·m | 23 % |

Torso pitch goes past its limit only when the robot leans fully forward with
both arms stretched out. In that pose it may sag. At zero it carries 46 N·m.

## Screens

`run_screens.sh` moves each joint on MuJoCo, PyBullet and Isaac by up to
0.5 rad and back, then checks Stop and the loss of the command heartbeat.
Results go to `/workspace/molar/robot_lab_runtime/r36-valkyrie-20261226`.

| Simulator | Result | What happened |
| --- | --- | --- |
| PyBullet | Passed | All 58 joints moved and came back, about 1.6 s per move. Stop and the lost heartbeat both held the robot still. Largest error at the end 0.0005 rad |
| Isaac | Passed | All 58 joints moved and came back, about 2.6 s per move. Stop drift 0.0001 rad, no drift after the lost heartbeat. Largest error at the end 0.0079 rad |
| MuJoCo, first run | No result | The run hit the launcher's 30-minute limit. The screen printed its report only at the end, so nothing was kept |
| MuJoCo, repeat of December 27 | Passed | All 58 joints moved and came back, about 1.1 s per move. Stop and the lost heartbeat both held the robot still. No measurable error at the end |

The reports are in `results/`.

## Why MuJoCo timed out

The pelvis collided with its own hips and torso. MuJoCo normally ignores contact
between a link and its parent, but not when the parent is fixed to the world.
Both hip yaw links start 97 mm inside the pelvis's convex hull.

`mujoco_move_probe.py` moves the joints one after another through the real
MuJoCo bridge, stepped by hand:

| | Before | After |
| --- | --- | --- |
| Pelvis contacts | both hip yaw links and the torso yaw link | none |
| Torso yaw to 0.5 rad | did not move | settles in 2.4 s |
| Hip yaw joints | pushed 0.10 to 0.13 rad off | hold |
| Contract fault | at the 4th joint: right knee pushed out of its range | none in 58 joints |

After the fault every command was refused, so the first screen waited out the
full time limit on each remaining joint.

The fix is one line in the robot's profile. `mujoco_base_contact_exclusions`
names the pelvis's three child links; the YuMi already used the same option.
The scenery still collides with those links. With only the two hips excluded,
torso yaw stays jammed.

One move still does not settle: the right hip roll to 0.417 rad swings the right
foot into the left one. That contact is real, and the screen then tests the
other direction.

`run_mujoco_repeat.sh` ran the screen again with the fix, and it passed
(`results/mujoco_repeat.txt`). The right hip roll was tested in the other
direction, as expected.

Of the other fixed-base arms with a mounted model, only the KUKA iiwa has such a
contact (link 1, 10 mm). All its joints settle with and without it, so its
profile is unchanged.

## Change to the screen

`scripts/screen_urdf_arm.py` now saves its report after every joint with
`--progress FILE`. It also stops, and names the joint, when the arm contract
reports a fault. Before, a fault made every later joint wait for its full time
limit. A fault already failed the screen, so passing results are unaffected.
