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

The rounds are queued and have not run yet.
