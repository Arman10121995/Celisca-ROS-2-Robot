# Robotiq 2F-140 on the FER: repeated pick and place on four backends (R5.7)

First round, December 27, 2026: **four of eight rounds passed.** MuJoCo and
Isaac placed both objects 10 of 10 times. PyBullet managed 9 of 10 with each
object, Gazebo none. The four failed rounds were repeated with three
corrections.

The criteria were fixed on 2026-12-26, before any simulation:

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

## First round

| Object | MuJoCo | Isaac | PyBullet | Gazebo |
|---|---|---|---|---|
| 4 cm cube | 10/10, up to 0.3 mm and 0.02° | 10/10, up to 2.0 mm and 0.53° | 9/10 | 0/10 |
| 100 mm box | 10/10, up to 1.7 mm and 0.28° | 10/10, up to 2.2 mm and 0.42° | 9/10 | 0/10 |

- **Gazebo, both objects.** The first grasp was refused: "fingers closed past
  the object". The source allows each finger joint 1000 N·m, and Gazebo used
  it. The pads closed about 4 mm into the part, so the check saw nothing
  between them. The coupled finger joints now get the 4 N·m of the driving
  joint (`gazebo_contract_effort`).
- **PyBullet, box, cycle 2.** The box slipped about 10 mm in the hand and
  landed 18.4 mm and 6.5° off. Two passing cycles were also poor (5.7 and
  7.3 mm). After closing, the finger angles spread over 22 mrad, against 3 mrad
  on Isaac, so soft finger couplings are the likely cause. They now use the
  2F-85's stiffer setting (`pybullet_gear_erp: 0.9`).
- **PyBullet, cube, cycle 10.** The arm's last joint rested 0.0000001 rad past
  its limit, and the controller refuses a command that starts out of range. The
  planner now starts from the limit when a joint is at most 0.01 rad past it.

None of the three corrections has run in a simulator yet.

The first round used an uncommitted version of `urdf_pick_place.py` with
another change in progress (the carried load's outline). It does not
affect a fixed arm's plan. The second round records the file's hash.

## Second round

Repeated both objects on Gazebo and PyBullet, with the same criteria and seed.

## Reproduce

`run_all.sh [cube-mujoco box-isaac ...]` runs the rounds under the physics
lock, `run_repeat.sh` the second round. `table.py [results-r2]` prints every
cycle.

## December 30 review

1 of 4 rounds passed in `results-r2`. Each link contains the individual attempts and measured errors.

| Robot, task and simulator | Successful attempts | Round |
|---|---:|---|
| [box-gazebo](results-r2/box-gazebo.json) | 0/1 | Fail |
| [box-pybullet](results-r2/box-pybullet.json) | 9/10 | Fail |
| [cube-gazebo](results-r2/cube-gazebo.json) | 8/10 | Fail |
| [cube-pybullet](results-r2/cube-pybullet.json) | 10/10 | Pass |
