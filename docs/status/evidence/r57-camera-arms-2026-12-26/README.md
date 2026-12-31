# Camera-guided grasps with five fixed arms (R5.7)

The first round was stopped by a fault in the test script (see
below). The criteria below were fixed on 2026-12-26, before any simulation.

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

## First round: test-script fault

The first round (FER with the 2F-85, MuJoCo) ended at its third move, the second
one guided by the camera: the camera did not find the cube. The camera image
shows the hand right above the cube, because the arm had never gone Home.

The arm controller gives itself a new id when heartbeats stop for half a second,
and refuses commands that carry an old id. The script paused for a second
between moves and then sent the Home command with the id it had read before the
pause. It waited 60 s and still reported Home as reached. The other rounds and
the ones with [a camera over both tables](../r57-place-camera-2026-12-26/README.md)
use the same function and would have failed the same way.

`move_home` now reads the current id first, and reports Home only when every
joint is measured there. The robot software and the pass criteria are unchanged.
The rerun is below. The first result is kept in
`results/superseded/robotiq_fer-mujoco-home-refused.json`.

## Offline check

At Home, none of the five arms covers the area where the cube can lie, as seen
from the camera. The nearest shadow is more than 12 cm away. This used the
meshes of the source models at the declared Home joints.

## Reproduce

`run_all.sh [robotiq_fer-mujoco yumi-isaac ...]` runs the rounds under the
physics lock. `table.py` prints one line per round.

## December 30 review

14 of 20 rounds passed in `results`. Each link contains the individual attempts and measured errors.

| Robot, task and simulator | Successful attempts | Round |
|---|---:|---|
| [franka_panda_panda-gazebo](results/franka_panda_panda-gazebo.json) | 4/5 | Fail |
| [franka_panda_panda-isaac](results/franka_panda_panda-isaac.json) | 4/5 | Fail |
| [franka_panda_panda-mujoco](results/franka_panda_panda-mujoco.json) | 4/5 | Fail |
| [franka_panda_panda-pybullet](results/franka_panda_panda-pybullet.json) | 20/20 | Pass |
| [robotiq140_fer-gazebo](results/robotiq140_fer-gazebo.json) | 14/20 | Fail |
| [robotiq140_fer-isaac](results/robotiq140_fer-isaac.json) | 20/20 | Pass |
| [robotiq140_fer-mujoco](results/robotiq140_fer-mujoco.json) | 20/20 | Pass |
| [robotiq140_fer-pybullet](results/robotiq140_fer-pybullet.json) | 14/16 | Fail |
| [robotiq_fer-gazebo](results/robotiq_fer-gazebo.json) | 20/20 | Pass |
| [robotiq_fer-isaac](results/robotiq_fer-isaac.json) | 20/20 | Pass |
| [robotiq_fer-mujoco](results/robotiq_fer-mujoco.json) | 20/20 | Pass |
| [robotiq_fer-pybullet](results/robotiq_fer-pybullet.json) | 20/20 | Pass |
| [umi_fer-gazebo](results/umi_fer-gazebo.json) | 20/20 | Pass |
| [umi_fer-isaac](results/umi_fer-isaac.json) | 20/20 | Pass |
| [umi_fer-mujoco](results/umi_fer-mujoco.json) | 20/20 | Pass |
| [umi_fer-pybullet](results/umi_fer-pybullet.json) | 20/20 | Pass |
| [yumi-gazebo](results/yumi-gazebo.json) | 20/20 | Pass |
| [yumi-isaac](results/yumi-isaac.json) | 19/20 | Fail |
| [yumi-mujoco](results/yumi-mujoco.json) | 20/20 | Pass |
| [yumi-pybullet](results/yumi-pybullet.json) | 20/20 | Pass |

The Panda and 2F-140 Gazebo failures have a known cause and a correction in code
([December 31](../r57-arm-repairs-2026-12-31/README.md)); the repeat is recorded there.
