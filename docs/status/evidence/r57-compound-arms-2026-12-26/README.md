# Four more arms carry the compound parts (R5.7)

So far only the Panda has carried parts made of several collision shapes. The
Robotiq 2F-85, UMI and Robotiq 2F-140 grippers on the Franka FER and the right
arm of the YuMi now accept the same four parts (`compound_payloads` in their
profiles). Each part is gripped by its post, 40 mm across and 68 mm high.

Criteria, fixed before the first run:

- Parts: `offset` (`arm_pick_place_offset`, centre of mass 17 mm beside the
  gripped post) and `arch` (`arm_pick_place_compound_arch`, a mesh foot with
  an opening). The boxes and closed-mesh parts share the arch's outline and
  are not run here.
- Ten moves back and forth between the two tables in one session, seed 1.
  Targets are up to 50 mm from the table centre on each axis and turned by up
  to 45 degrees, as in the Panda's off-centre round of December 24.
- A move passes when the pick-place node's own checks pass and the part rests
  within 10 mm and 5 degrees of its target, by simulator truth. A refused plan
  is a failed move. A round passes when all ten moves do.
- One round per arm, part and simulator: 32 rounds.

## Planner check, without a simulator

`compound_plan.py` plans the same ten seeded targets for each arm and part
(`planner-check.txt`). It shows that the hand clears the foot of the part and the
tables. It does not test the grip.

## Results

See the individual rounds below.

## December 30 review

27 of 32 rounds passed in `results`. Each link contains the individual attempts and measured errors.

| Robot, task and simulator | Successful attempts | Round |
|---|---:|---|
| [robotiq140_fer-arch-gazebo](results/robotiq140_fer-arch-gazebo.json) | 10/10 | Pass |
| [robotiq140_fer-arch-isaac](results/robotiq140_fer-arch-isaac.json) | 10/10 | Pass |
| [robotiq140_fer-arch-mujoco](results/robotiq140_fer-arch-mujoco.json) | 8/10 | Fail |
| [robotiq140_fer-arch-pybullet](results/robotiq140_fer-arch-pybullet.json) | 9/10 | Fail |
| [robotiq140_fer-offset-gazebo](results/robotiq140_fer-offset-gazebo.json) | 10/10 | Pass |
| [robotiq140_fer-offset-isaac](results/robotiq140_fer-offset-isaac.json) | 10/10 | Pass |
| [robotiq140_fer-offset-mujoco](results/robotiq140_fer-offset-mujoco.json) | 10/10 | Pass |
| [robotiq140_fer-offset-pybullet](results/robotiq140_fer-offset-pybullet.json) | 5/10 | Fail |
| [robotiq_fer-arch-gazebo](results/robotiq_fer-arch-gazebo.json) | 10/10 | Pass |
| [robotiq_fer-arch-isaac](results/robotiq_fer-arch-isaac.json) | 10/10 | Pass |
| [robotiq_fer-arch-mujoco](results/robotiq_fer-arch-mujoco.json) | 10/10 | Pass |
| [robotiq_fer-arch-pybullet](results/robotiq_fer-arch-pybullet.json) | 10/10 | Pass |
| [robotiq_fer-offset-gazebo](results/robotiq_fer-offset-gazebo.json) | 10/10 | Pass |
| [robotiq_fer-offset-isaac](results/robotiq_fer-offset-isaac.json) | 10/10 | Pass |
| [robotiq_fer-offset-mujoco](results/robotiq_fer-offset-mujoco.json) | 10/10 | Pass |
| [robotiq_fer-offset-pybullet](results/robotiq_fer-offset-pybullet.json) | 10/10 | Pass |
| [umi_fer-arch-gazebo](results/umi_fer-arch-gazebo.json) | 10/10 | Pass |
| [umi_fer-arch-isaac](results/umi_fer-arch-isaac.json) | 10/10 | Pass |
| [umi_fer-arch-mujoco](results/umi_fer-arch-mujoco.json) | 10/10 | Pass |
| [umi_fer-arch-pybullet](results/umi_fer-arch-pybullet.json) | 10/10 | Pass |
| [umi_fer-offset-gazebo](results/umi_fer-offset-gazebo.json) | 10/10 | Pass |
| [umi_fer-offset-isaac](results/umi_fer-offset-isaac.json) | 10/10 | Pass |
| [umi_fer-offset-mujoco](results/umi_fer-offset-mujoco.json) | 10/10 | Pass |
| [umi_fer-offset-pybullet](results/umi_fer-offset-pybullet.json) | 10/10 | Pass |
| [yumi-arch-gazebo](results/yumi-arch-gazebo.json) | 10/10 | Pass |
| [yumi-arch-isaac](results/yumi-arch-isaac.json) | 8/10 | Fail |
| [yumi-arch-mujoco](results/yumi-arch-mujoco.json) | 10/10 | Pass |
| [yumi-arch-pybullet](results/yumi-arch-pybullet.json) | 10/10 | Pass |
| [yumi-offset-gazebo](results/yumi-offset-gazebo.json) | 10/10 | Pass |
| [yumi-offset-isaac](results/yumi-offset-isaac.json) | 8/10 | Fail |
| [yumi-offset-mujoco](results/yumi-offset-mujoco.json) | 10/10 | Pass |
| [yumi-offset-pybullet](results/yumi-offset-pybullet.json) | 10/10 | Pass |
