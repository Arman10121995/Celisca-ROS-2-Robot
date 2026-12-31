# One camera for both tables (R5.7)

The criteria below were fixed on 2026-12-26,
before any simulation.

The first attempt (FER with the 2F-85 on MuJoCo, 2026-12-27) never started. The task
script imported a new module, `carried_payload`, that was not installed yet. The
module is installed now and the case was rerun
(`results/superseded/robotiq_fer-mujoco-not-started.json`).

On `arm_pick_place_lab` the overhead camera sees only the pickup table, so the
arm needs simulator truth to pick the cube up from the other one. The map
`arm_pick_place_two_view` has the same tables and cube, but its camera hangs
between the tables with the long side of its image across them. It sees both, so
every grasp can be planned from the camera.

| Arm and gripper | Profile |
|---|---|
| FER, Robotiq 2F-85 | `asset_robotiq_fer` |
| YuMi, right arm | `asset_yumi` |
| Panda with its own hand | `asset_franka_panda_panda` |

- One round per arm on MuJoCo, PyBullet, Gazebo and Isaac: 12 rounds, seed 1,
  the 4 cm cube.
- Each round has twenty moves, ten in each direction. Before every move the arm
  goes Home and the camera measures the cube.
- Targets, tolerances and the pass rule are those of the
  [camera-guided rounds](../r57-camera-arms-2026-12-26/README.md): 80 mm and
  45 degrees of spread; 10 mm and 5 degrees of error, by simulator truth; a round
  passes when all twenty moves do.

## Offline check

- **View at Home.** The camera hangs at x 0.64 m, 14 cm beyond the centres of the
  tables. From x 0.50 m, YuMi's folded arm would hide part of the place table.
  From 0.64 m the nearest shadow is about 5 cm from where the cube can lie (YuMi)
  and at least 9 cm away for the FER and Panda.
- **Estimate.** The unchanged pose estimator was run on 600 ray-cast images, 150
  for each table from both camera positions, with 1 mm of depth noise. It
  accepted all of them. From x 0.64 m the largest position error was 3.2 mm and
  the largest heading error 4.8 degrees. The images are 320 pixels wide, so the
  cube's top is only about 14 pixels across. Closing the gripper turns the cube
  square to the fingers, which should remove most of the heading error; the rounds will show it.

## Reproduce

`run_all.sh [robotiq_fer-mujoco yumi-isaac ...]` runs the rounds under the
physics lock. `table.py` prints one line per round. `view_check.py` repeats the
ray-cast check.

## December 30 review

8 of 12 rounds passed in `results`. Each link contains the individual attempts and measured errors.

| Robot, task and simulator | Successful attempts | Round |
|---|---:|---|
| [franka_panda_panda-gazebo](results/franka_panda_panda-gazebo.json) | 18/19 | Fail |
| [franka_panda_panda-isaac](results/franka_panda_panda-isaac.json) | 18/19 | Fail |
| [franka_panda_panda-mujoco](results/franka_panda_panda-mujoco.json) | 18/19 | Fail |
| [franka_panda_panda-pybullet](results/franka_panda_panda-pybullet.json) | 18/19 | Fail |
| [robotiq_fer-gazebo](results/robotiq_fer-gazebo.json) | 20/20 | Pass |
| [robotiq_fer-isaac](results/robotiq_fer-isaac.json) | 20/20 | Pass |
| [robotiq_fer-mujoco](results/robotiq_fer-mujoco.json) | 20/20 | Pass |
| [robotiq_fer-pybullet](results/robotiq_fer-pybullet.json) | 20/20 | Pass |
| [yumi-gazebo](results/yumi-gazebo.json) | 20/20 | Pass |
| [yumi-isaac](results/yumi-isaac.json) | 20/20 | Pass |
| [yumi-mujoco](results/yumi-mujoco.json) | 20/20 | Pass |
| [yumi-pybullet](results/yumi-pybullet.json) | 20/20 | Pass |

The Panda failures have a known cause and a correction in code
([December 31](../r57-arm-repairs-2026-12-31/README.md)); the repeat is recorded there.
