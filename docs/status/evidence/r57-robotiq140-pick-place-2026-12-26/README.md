# Robotiq 2F-140 on the FER: repeated pick and place on four backends (R5.7)

Not run yet. The criteria below were fixed on 2026-12-26, before any simulation:

- Two objects. The 4 cm cube in `arm_pick_place_lab`, and a 100 x 100 x 80 mm,
  200 g box in `arm_pick_place_wide`. The box is wider than the 2F-85 opens
  (85 mm) on both horizontal sides, so only the wider gripper can take it.
- Each object goes back and forth between the two tables ten times in one
  session. Seed 1; targets up to 80 mm (cube) or 60 mm (box) from the table
  centre on each axis, turned by up to 45 degrees.
- A cycle passes when the pick-place node's own checks pass and the object
  rests within 10 mm and 5 degrees of its target, by simulator truth. A round
  passes when all ten cycles do. One round per object and backend.
- A refused plan counts as a failed cycle.

## The gripper as modelled

- The source is ROS-Industrial's BSD-2 description. Its pads are 128.5 mm apart
  when open, not the nominal 140 mm. The lab uses the source geometry and
  accepts objects from 10 to 115 mm wide.
- One declared lab servo drives the knuckle. The five other finger joints
  follow through the source's mimic ratios.

## Offline check

The planner found a path for all 16 cases tried (both objects, four headings,
both directions). That says nothing about holding the object under physics.

## Reproduce

`run_all.sh [cube-mujoco box-isaac ...]` runs the rounds under the physics
lock. `table.py` prints every cycle.
