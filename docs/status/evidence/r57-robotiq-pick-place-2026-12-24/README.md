# Robotiq 2F-85 on the FER: repeated pick and place on four backends (R5.7)

Criteria, fixed before the ten-move rounds:

- The 4 cm cube goes back and forth between the two tables ten times in one
  session. Targets are the Panda round's: seed 1, up to 80 mm from the table
  centre on each axis, turned by up to 45 degrees.
- A cycle passes when the pick-place node's own checks pass and the cube
  rests within 10 mm and 5 degrees of its target, by simulator truth. A round
  passes when all ten cycles do. One round per backend.
- A refused plan counts as a failed cycle.
- `panda-gazebo` repeats the Panda's cube round, because this work changed the
  Gazebo launch file and the coupled-finger plugin that round uses.

## Fixed before the ten-move rounds

Two-move probes (not kept as evidence) showed what the lab lacked for this hand:

- The planner and the hold check now follow a linkage. The 2F-85's pads move
  on an arc, 14 mm further along the tool when closed, so grasps are planned
  at the gap that holds the object (`pad_reach`, measured on the source
  collision meshes). Whether the fingers closed past the object is judged on
  the driven knuckle.
- Gazebo refused the robot because the source gives `fer_link4` principal
  moments of inertia that no rigid body can have. The Gazebo launch now
  raises such moments to the nearest valid ones and logs each repair.
- Gazebo starts joints at zero, which is outside the range of `fer_joint4`.
  The lab's Gazebo servo can now set a start position.

## Changed after the first rounds

First rounds (`superseded/*-round1.json`): MuJoCo and the Panda check passed
10 of 10. PyBullet stopped at cycle 6, Gazebo at cycle 5 and Isaac at cycle 3,
each on a stage timeout. The pass criteria are unchanged.

- PyBullet: fingers count as stopped when they move less than 0.5 mm in half a
  second. For this hand the number was applied to shaft angles, as 0.5 mrad,
  or about 0.06 mm at the pads. The limit is now converted to the shaft angle
  that moves the pads 0.5 mm (4.4 mrad). The limit in millimetres is the same.
- Isaac: the shoulder sagged 10 mrad under the heavier hand, on the edge of
  the settling tolerance. The simulator now compensates gravity for this arm
  (`isaac_native_gravity_compensation`), as the real FER's controller does.

## Changed after the second rounds

Second rounds (`superseded/*-round2.json`): MuJoCo, PyBullet and Isaac passed
10 of 10. Gazebo timed out on the first close, with the fingers resting on the
cube.

- The unit error above was first blamed for Gazebo too. A 500 Hz recording
  showed fingers moving less than 0.1 mrad in half a second, so it was not
  the cause.
- The half second was counted in wall time, while the checks run every 0.1 s
  of simulated time and Gazebo ran at about 0.4 of real time. The window now
  uses simulated time, as the stage deadline already did. Gazebo still failed
  in the third rounds, so this was not the cause either.
- This changes the shared pick-place node, so all five rounds were run again.

## Changed after the third rounds

Third rounds (`superseded/*-round3.json`): PyBullet, Isaac and the Panda check
passed 10 of 10. Gazebo again timed out on the first close. MuJoCo stopped in
its first cycle with a "heartbeat" rejection.

- Gazebo, cause measured in a one-cycle probe: the node judges a close by how
  far the fingers moved, but took their starting position after its metered
  close had ended, with the fingers already on the cube. It now takes it
  before the first closing command, and the probe passed.
- MuJoCo, the rejection: a latched fault makes the articulation reject every
  later command, and the node reported the rejection instead of the fault. It
  now names the fault. The fault did not recur, so which joint caused it is
  not known.
- MuJoCo, the grasp: a ten-move probe with seed 1 then passed only eight. One
  cube landed 10.1 mm off and the next was dropped on the way, so the earlier
  10 of 10 rounds had little margin. On the recorded scene, the cube slid 5 mm
  up the pads as they closed, and the pads leaned 1.6 degrees under their own
  squeeze and held it by the top edge. The source URDF gives the finger joints
  no motor inertia, and MuJoCo's coupling between the finger links was soft.
  The overlay now declares the inertia of MuJoCo Menagerie's 2F-85 model
  (`mujoco_joint_armature`) and stiff couplings (`mujoco_stiff_couplings`).
  With both, the cube moved less than 1 mm in the same scene. Friction, force
  limits and pass criteria are unchanged.
- A repeat of the ten-move probe passed 10 of 10, at most 0.2 mm off. All five
  rounds were then run again.

## Results

One round of ten moves each, all with the same final code. All 50 passed.

| Robot | Simulator | Passed | Largest position error | Largest heading error |
| --- | --- | --- | --- | --- |
| FER with 2F-85 | MuJoCo | 10/10 | 0.3 mm | 0.0 deg |
| FER with 2F-85 | PyBullet | 10/10 | 0.8 mm | 0.5 deg |
| FER with 2F-85 | Isaac | 10/10 | 0.6 mm | 0.1 deg |
| FER with 2F-85 | Gazebo | 10/10 | 2.0 mm | 0.7 deg |
| Panda | Gazebo | 10/10 | 0.5 mm | 0.4 deg |

`python3 table.py` prints every cycle.

The pick-place node is shared, so other robots that use it were run once each
with the final code (`run_recheck.sh`, `results/recheck/`). All six passed:

- Panda, the same ten cube moves: 10/10 on MuJoCo (worst 0.4 mm), PyBullet
  (0.5 mm) and Isaac (5.3 mm).
- TIAGo camera fetch in `mobile_fetch_lab`: MuJoCo and PyBullet, including
  the withdrawal check.
- Stretch 3 camera fetch with Nav2: PyBullet, including the withdrawal check.

## Limits

- Display mode, direct planning, object poses from the simulator.
- One object, one seed and one round per simulator. Faults were found and
  fixed between rounds, always with this same seed.
- The one MuJoCo joint fault of the third rounds is unexplained. It was not
  seen in the 20 moves with the final settings.
- The finger inertias are MuJoCo Menagerie's values, not measurements.
- Not run through the GUI.
- Gazebo: the 10/10 round above did not repeat reliably. The cube crept along
  the pads and a later round failed. The cause is fixed, and four seeds then
  passed 40/40 within 0.4 mm
  ([re-check](../r57-yumi-pick-place-2026-12-24/README.md#re-check-of-other-arms)).
- Panda on Isaac: the arm did not settle at Home before the moves
  (`home_reached` is false). Its earlier Isaac rounds show the same.
- TIAGo on Isaac, Stretch on Isaac and the F100 were not rerun with the
  changed node.

Run a round with `bash run_all.sh robotiq-gazebo`. It overwrites that receipt.
