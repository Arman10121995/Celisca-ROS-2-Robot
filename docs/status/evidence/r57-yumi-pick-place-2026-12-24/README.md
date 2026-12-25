# YuMi right arm: repeated pick and place on four backends (R5.7)

Criteria, the same as in the Panda and Robotiq rounds:

- The 4 cm cube goes back and forth between the two tables of
  `arm_pick_place_lab` ten times in one session. Seed 1, targets up to 80 mm
  from the table centre on each axis, turned by up to 45 degrees.
- A cycle passes when the pick-place node's own checks pass and the cube
  rests within 10 mm and 5 degrees of its target, by simulator truth. A round
  passes when all ten cycles do. A refused plan counts as a failed cycle.
- The robot stands at x 0.07 m, y 0.12 m, where its right arm reaches both
  tables.

## Results

| Simulator | Round | Passed | Largest position error | Largest heading error |
| --- | --- | --- | --- | --- |
| MuJoCo | 2 | 10/10 | 1.6 mm | 1.4 deg |
| PyBullet | 2 | 10/10 | 1.4 mm | 0.6 deg |
| Isaac | 2 | 10/10 | 1.2 mm | 0.3 deg |
| Gazebo | 5 | 10/10 | 1.1 mm | 0.1 deg |

The arm reached Home before the moves in all four. Only Gazebo has rounds 3
to 5: every change after round 2 affects Gazebo alone.

## Earlier rounds

Round 1 (`results/1`): MuJoCo, PyBullet and Isaac passed 10 of 10. Gazebo
crashed at launch.

- Gazebo: the lab's coupled-finger plugin rejected a gripper that starts fully
  open, because it kept a small margin from the joint limit. It now accepts
  any start within the limits and moves it inside the margin.
- MuJoCo passed its moves without reaching Home. The parked left arm was
  pressing on the torso, whose collision shape there is a convex hull. Its
  parking pose now clears the hull.

Round 2 (`results/2`): MuJoCo, PyBullet and Isaac passed 10 of 10. Gazebo
failed its first pick with a stale object pose.

- Gazebo slowed about five times when the fingers touched the cube. Each
  finger's collision mesh has 1190 triangles, 62 of them on the flat pad. The
  four fingers now collide as the bounding boxes of their meshes
  (`gazebo_box_collisions`), which leaves the pad surface where it was. The
  pick then passed.

Rounds 3 and 4 (`results/3`, `results/4`) ran Gazebo only and passed 10 of 10,
at most 2.6 mm and 1.9 mm off. Round 5 followed the finger fix described below.

## Re-check of other arms

The coupled-finger plugin is shared, so the arms that use it repeated their
ten Gazebo cube moves (`run_recheck.sh`, `results/recheck/`). The Panda passed
10 of 10. The FER with the Robotiq 2F-85 did not: a round stopped at its fourth
move because the arm never reached its lowering target. The cube was creeping
along the pads during the carry and touched the table early.

**Cause.** A blocked gripper kept commanding its full closing speed. The
coupling only corrects a joint once its error outweighs that speed, so each
joint could sit up to 5 mrad from the others. The two driven knuckles drifted
apart inside that band and the pads carried the cube sideways.

**Fix.** The plugin now commands only slightly more than the speed the group
is actually moving at. The fingers press as hard as before, and stay within
0.7 mrad of each other.

2F-85 on Gazebo, ten moves per seed:

| Version | Seeds | Passed | Largest error | Most creep in a carry | Longest carry |
| --- | --- | --- | --- | --- | --- |
| Mesh fingertips | 1-4 | 39/40 | 13.7 mm | 4.9 mm | 33 s |
| Box fingertips | 1-4 | 39/40 | 3.5 mm | 2.9 mm | 10 s |
| Box fingertips and the fix | 1-4 | 40/40 | 0.4 mm | 0.3 mm | 10 s |

- The first round, which stopped at move 4, is not in the table
  (`mesh-pads/asset_robotiq_fer-gazebo-round1.json`).
- The first two versions also ended a lowering early once the cube rested on
  the table. That rule hid part of the problem. It never triggered in the
  rounds with the fix and has been removed.
- The errors count only cubes that were placed. The failed move of the second
  version timed out while lowering.
- Carry times are wall time.

The other grippers with the fix, on Gazebo:

| Robot | Task | Passed | Largest error |
| --- | --- | --- | --- |
| YuMi | Cube, round 5 above | 10/10 | 1.1 mm |
| Panda | Cube | 10/10 | 0.5 mm |
| Panda | Off-centre part | 10/10 | 0.9 mm |
| Panda | Can on its side (`run_panda_parts.sh`) | 1/1 | not measured |

`before-lead/` holds the Panda's cube rounds before the fix (10/10 twice,
0.4 mm). `asset_yumi-gazebo-default-spawn.json` is not a valid YuMi round: it
was started without the robot's offset, so two targets were out of reach.
`python3 table_recheck.py` prints every receipt.

## Limits

- Display mode, direct planning, object poses from the simulator. One object,
  one seed and one round per simulator with the final settings.
- The 2F-85's fingertip box on Gazebo is 27 by 57 mm, larger than its 22 by
  38 mm pad, so it can hold parts there that the real pad would miss.
- Right arm only. The left arm stays parked, and nothing uses both arms.
- The source URDF holds round placeholder values: every arm link weighs 2 kg
  with the same inertia, and every arm joint allows 300 N m. The servo gains
  are the lab's. Speeds, forces and errors on the real robot will differ.
- Finger boxes on Gazebo are up to about 5 mm wider than the real finger near
  the tip, so they can touch things there earlier.
- On MuJoCo, contacts are off between the torso and the first two links of
  each arm, because the torso's convex hull encloses the shoulders. The
  simulator also turned off eight contact pairs between the two wrists, which
  overlap in the all-zero pose. A real collision there would go unnoticed.
- Not run through the GUI.

Run a round with `ROUND=6 bash run_all.sh gazebo`.
