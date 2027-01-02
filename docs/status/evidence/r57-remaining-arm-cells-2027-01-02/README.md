# Arm tasks that one hand had not done yet (R5.7)

Every arm with a hand has repeated the same pick-and-place tasks on MuJoCo, PyBullet, Gazebo and Isaac Sim,
with three gaps in the [support matrix](../support-matrix-2026-12-26/README.md):

| Arm | Missing task | Map |
|---|---|---|
| FER with the UMI hand | cube, every grasp planned from the camera over both tables | `arm_pick_place_two_view` |
| FER with the Robotiq 2F-140 | the same | `arm_pick_place_two_view` |
| Panda with its own hand | ten moves of the part with the arch foot | `arm_pick_place_compound_arch` |

The Panda has placed the arch part [before](../r57-mesh-payload-2026-12-07/README.md), but not in a round of ten
seeded moves.

## Offline checks

- The planner finds all ten moves of the Panda's round. The command is the one in
  [compound_plan.py](../r57-compound-arms-2026-12-26/compound_plan.py), with `10 0.05
  asset_franka_panda_panda arm_pick_place_compound_arch`.
- At Home neither hand hides any part of the two areas where the cube can lie from the camera
  ([home_shadow.py](home_shadow.py), 4050 rays for each hand).

## Rules, fixed before any result

[run_all.sh](run_all.sh) runs the three tasks on the four simulators, 12 rounds with seed 1.

1. The limits are those of the earlier rounds: every placement at most 10 mm and 5 degrees off by simulator
   truth. A camera round needs 20 of 20 moves, the arch round 10 of 10.
2. Every round counts. Only one that never started is repeated.
3. The 2F-140 uses the settings of its [gentle carry](../r57-gentle-carry-2027-01-02/README.md). If that round
   removes them, the 2F-140's rounds here are repeated without them and both results are kept.

## Results

Pending.
