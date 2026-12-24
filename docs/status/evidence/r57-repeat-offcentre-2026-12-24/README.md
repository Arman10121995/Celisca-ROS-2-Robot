# Panda pick and place: repeated moves to random targets, and an off-centre part (R5.7)

Criteria, fixed before the first run:

- `cube`: the 4 cm cube goes back and forth between the two tables ten
  times in one session. Each target is drawn from seed 1: up to 80 mm from
  the table centre on each axis, turned by up to 45 degrees. Each cycle starts
  where the previous one left the cube.
- `offset`: the off-centre part (`arm_pick_place_offset`, centre of mass
  17 mm beside the gripped post), the same ten targets.
- A cycle passes when the pick-place node's own checks pass and the object
  rests within 10 mm and 5 degrees of its target, by simulator truth. A
  round passes when all ten cycles do. One round per object and backend.
- A refused plan counts as a failed cycle.

## Changed after the first MuJoCo rounds, before any other round

The first MuJoCo rounds are kept in `superseded/`: the cube passed 10 of 10
but turned 2.7-3.8 degrees in the hand every time, and the off-centre part
passed 7 of 10.

- Robot: an offline replay of the grasp reproduced both faults. The pads'
  contacts were soft (2-3 mm deep) and had no torsional friction, so the cube
  crept, and the part tipped about the pad axis and lagged the hand. The
  Panda's finger links now have firm MuJoCo contacts with torsional friction
  (`mujoco_firm_pads`). Friction coefficients and limits are unchanged.
- Targets for `offset` only: offsets up to 50 mm instead of 80 mm. The
  part's foot reaches 85 mm from the post, so 80 mm offsets can put it over
  the edge of the 300 mm table. The planner correctly refused cycle 5 of the
  first round for that reason. The seed, the turns and the pass criteria are
  unchanged.

## Changed after the first Gazebo rounds

The first Gazebo rounds failed and are kept in `superseded/*-gazebo-mesh-pads.json`:
the cube passed 9 of 10 (one cycle ended 17.2 mm away), and the off-centre
part passed 1 cycle and stopped the round at cycle 3. A replay of the grasp in
a bare Gazebo world showed three faults, which were fixed first. The criteria,
targets and the other backends are unchanged.

- The finger command went exactly to the 40 mm joint stop, where the fingers
  jammed or were thrown inwards. The coupled finger servo now stays 0.5 mm
  inside every joint's limits.
- The finger meshes touched a round post along about 1 mm, so nothing resisted the part
  turning about the pad axis. Each finger link has a box over its pad
  face (`gazebo_finger_pads`).
- Gazebo's default collision detector (ODE) still let the part swing
  14 degrees with the boxes. Robots that declare pads now run with FCL.

## Changed after the second Gazebo rounds

With those three fixes the lab rounds got worse: cube 3 of 10, off-centre part
0 of 10 (`superseded/*-gazebo-pads-fcl.json`). The replay had missed the
cause because it moved the arm with a smooth servo and the lab did not.

- Fortress's `JointPositionController` ignores its gains when
  `use_velocity_commands` is set, and closes the whole position error in one physics
  step. The lab sends references 50 times a second, so every arm joint
  jumped 0.007 rad in 2 ms, 50 times a second, and shook the part in the
  hand. The replay with this servo showed the same failure: 14-18 degrees
  of swing, against 1.5 degrees or less with a finite gain.
- The Panda's arm joints now run on the lab's own servo with a gain of 20 per
  second (`gazebo_smooth_servo`). Other robots still use the stock controller
  until they are measured with the new one.

## Changed after the third Gazebo rounds

The third rounds (`superseded/*-gazebo-smooth-servo.json`): cube 10 of 10,
off-centre part failed at cycle 3. Seeded replays then showed that the pad
boxes and FCL had not removed the cause. With every detector, pad shape and
step size tried, some seeds still swung 10-35 degrees.

- Cause: Gazebo's physics engine (DART) treats contacts as rigid points
  without torsional friction. It may put a finger's whole squeeze on one point, and
  the part then swings about that point until it meets the palm.
- The finger servo now adds that friction torque, limited to 0.005 m times
  the finger force (`gazebo_grip_torsion`). 0.005 m is MuJoCo's default and
  is what the MuJoCo rounds use. It is not a measured Panda value.
- With it, eight seeds for each of four replayed moves turned the part 2.1 degrees at
  most, using the plain finger meshes and the default detector. The pad boxes
  and FCL are removed again.

## Results

One round of ten moves each. All 80 cycles passed.

| Object | Simulator | Passed | Largest position error | Largest heading error |
| --- | --- | --- | --- | --- |
| Cube | MuJoCo | 10/10 | 0.4 mm | 0.2 deg |
| Cube | PyBullet | 10/10 | 0.6 mm | 1.3 deg |
| Cube | Isaac | 10/10 | 5.9 mm | 0.3 deg |
| Cube | Gazebo | 10/10 | 0.4 mm | 0.3 deg |
| Off-centre part | MuJoCo | 10/10 | 0.5 mm | 0.2 deg |
| Off-centre part | PyBullet | 10/10 | 7.9 mm | 0.6 deg |
| Off-centre part | Isaac | 10/10 | 6.7 mm | 0.9 deg |
| Off-centre part | Gazebo | 10/10 | 0.3 mm | 0.5 deg |

`python3 table.py` prints every cycle.

The Panda's six earlier scenes (cube, can, lying can, three stepped parts)
were run once each after the MuJoCo change and once each after the last
Gazebo change. All 12 passed (`results/recheck/`; the MuJoCo files have no
suffix).

## Limits

- Display mode, direct planning, object poses from the simulator.
- One seed and one round per cell. PyBullet and Isaac reached 6-8 mm of the
  10 mm limit; the cause was not investigated.
- The off-centre part is always gripped by its centred post, on flat tables.
- Only the Panda uses the new Gazebo servo and grip friction, and the firm MuJoCo pads.

Run a round with `bash run_all.sh offset-gazebo`. It overwrites that receipt.
