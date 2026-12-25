# UMI gripper on the FER: repeated pick and place on four backends (R5.7)

Criteria, the same as in the Panda, Robotiq and YuMi rounds:

- The 4 cm cube goes back and forth between the two tables of
  `arm_pick_place_lab` ten times in one session. Targets lie up to 80 mm from
  the table centre on each axis, turned by up to 45 degrees.
- A cycle passes when the pick-place node's own checks pass and the cube
  rests within 10 mm and 5 degrees of its target, by simulator truth. A round
  passes when all ten cycles do.

## Results

Round 2, with the final settings:

| Simulator | Seed | Passed | Largest position error | Largest heading error |
| --- | --- | --- | --- | --- |
| MuJoCo | 1 | 10/10 | 0.6 mm | 0.02 deg |
| PyBullet | 1 | 10/10 | 0.2 mm | 0.6 deg |
| Isaac | 1 | 10/10 | 0.6 mm | 0.8 deg |
| Gazebo | 1 | 10/10 | 3.5 mm | 0.01 deg |
| Gazebo | 2 | 10/10 | 2.8 mm | 1.1 deg |
| Gazebo | 3 | 10/10 | 4.3 mm | 1.0 deg |
| Gazebo | 4 | 10/10 | 4.1 mm | 0.01 deg |

The arm reached Home before the moves with seed 1 on all four simulators.

## Earlier round

Round 1 (`results/1`): MuJoCo, PyBullet and Isaac passed 10 of 10. Gazebo
failed its first move, with the cube turned by 156 degrees.

- **Gazebo.** The cube spun about the line between the pads. The lab's
  torsional friction only recognised a squeeze by fingers that close towards
  lower joint positions, and the UMI fingers close towards higher ones.
  `gazebo_grip_closes_up: true` now says so.
- **MuJoCo** passed its moves without reaching Home. On the straight joint
  path from the all-zero pose to Home, the long gripper runs into the
  shoulder. The robot now starts at Home on every simulator
  (`spawn_at_home: true`).

## Open problem: the cube slips on Gazebo

While the arm moves, the cube slides along the pads by up to a few
millimetres. It stays put while the arm is at rest. The other three simulators
do not show this, and it accounts for the larger Gazebo errors above.

The two fingers also flicker by about 0.05 mm against each other, as wide as
the coupling lets them. One recorded round with that band four times narrower
(`results/lead-test`, 10/10) still slipped, up to 3.3 mm. So the flicker is
not the cause, and the change was not kept. The cause is unknown.

## Re-check

- The UMI's arm transport (R5.8) still passes on PyBullet and Isaac, placing
  within 0.3 mm. It uses the same profile.
- The Panda still makes its ten cube moves on Gazebo, at most 0.8 mm off. It
  uses the same finger plugin. The 2F-85 and the YuMi were not repeated; the
  plugin changes only for a gripper that sets the new option.

`python3 table.py` prints every receipt.

## Limits

- Display mode, direct planning, object poses from the simulator. One object,
  and one seed outside Gazebo.
- The soft fingers are rigid here, so their compliance is not modelled.
- On Gazebo the finger holders collide as boxes. The flat pads stay in place.
- The torsional friction coefficient (0.005 m) is MuJoCo's default, not a
  measured value.
- Not run through the GUI.

Run a round with `ROUND=3 SEED=5 bash run_all.sh gazebo`.
