# NASA Valkyrie: joint control of the complete robot (R3.6, 2026-12-26)

**State: implemented, experimental. The simulator screens are queued and have not run yet.**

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
