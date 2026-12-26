# NASA Valkyrie: joint control of the complete robot (R3.6, 2026-12-26)

**State: implemented, experimental. PyBullet passed. MuJoCo gave no result and is
queued again. Isaac is running.**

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
| MuJoCo | No result | The run hit the launcher's 30-minute limit. The screen printed its report only at the end, so nothing was kept |
| Isaac | Running | |

The cause on MuJoCo is not known yet. `run_mujoco_repeat.sh` runs that screen
again with a longer limit. Checks without a simulation ruled some causes out:

- No joint starts outside its range, and gravity is far below every motor
  limit in the poses the screen uses.
- One control step takes 0.34 ms, so the 58 joints do not slow it down much.
- The only contact between the robot's own links is at the right hip roll
  target of 0.417 rad, where the right leg meets the left one (feet 26 mm into
  each other). The screen then tries the other direction, so this alone does
  not explain 30 minutes.

`scripts/screen_urdf_arm.py` now saves its report after every joint with
`--progress FILE`. It also stops, and names the joint, when the arm contract
reports a fault. Before, a fault made every later joint wait for its full time
limit. A fault already failed the screen, so passing results are unaffected.
