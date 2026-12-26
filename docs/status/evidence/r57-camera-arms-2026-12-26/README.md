# Camera-guided grasps with five fixed arms (R5.7)

Not run yet. The criteria below were fixed on 2026-12-26, before any simulation.

Until now only the URDF Panda had picked up objects from a camera estimate, one
move at a time. The overhead camera and the look step already work for every
fixed arm with a pick-and-place profile. These rounds measure whether they do.

| Arm and gripper | Profile |
|---|---|
| FER, Robotiq 2F-85 | `asset_robotiq_fer` |
| FER, UMI gripper | `asset_umi_fer` |
| YuMi, right arm | `asset_yumi` |
| FER, Robotiq 2F-140 | `asset_robotiq140_fer` |
| Panda with its own hand | `asset_franka_panda_panda` |

- One round per arm on MuJoCo, PyBullet, Gazebo and Isaac: 20 rounds. Map
  `arm_pick_place_lab`, the 4 cm cube, seed 1.
- The camera sees the pickup table only. So each round has ten pairs of moves.
  The arm goes Home, the camera measures the cube, and the arm carries it to the
  other table. The cube then returns to a new random pose on the pickup table,
  planned from simulator truth.
- Targets are up to 80 mm from the table centre on each axis, turned by up to
  45 degrees.
- A move passes when the pick-place node's own checks pass and the cube rests
  within 10 mm and 5 degrees of its target, by simulator truth. The heading is
  compared modulo 90 degrees, because the cube's sides look alike.
- A round passes when all twenty moves do. A move that the node fails or refuses
  ends the round.

## Offline check

At Home, none of the five arms covers the area where the cube can lie, as seen
from the camera. The nearest shadow is more than 12 cm away. This used the
meshes of the source models at the declared Home joints.

## Reproduce

`run_all.sh [robotiq_fer-mujoco yumi-isaac ...]` runs the rounds under the
physics lock. `table.py` prints one line per round.
