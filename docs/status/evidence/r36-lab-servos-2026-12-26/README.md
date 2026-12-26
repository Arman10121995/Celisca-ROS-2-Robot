# R2 upper bodies, R2 gripper and PR2 arms on lab servos (R3.6)

Not run yet; queued. Implemented, experimental.

These five imported models came without a controller. The lab now adds position
servos sized from each joint's own effort limit.

| Profile | Moving part |
|---|---|
| `asset_r2_description_r2c_sim_upperbody_dynamics` | R2C upper body |
| `asset_r2_description_r2b_sim_upperbody_dynamics` | R2B upper body |
| `asset_r2_description_r2c5_dynamics` | R2C5 upper body |
| `asset_r2_description_r2_left_gripper` | R2 foot gripper |
| `asset_pr2` | PR2 arms, head and torso |

- Simulators: MuJoCo, PyBullet and Isaac, 15 screens, one run each.
- Each position joint moves 0.5 rad and back. It passes when it settles within
  0.03 rad in 60 s and then stays within 0.06 rad for a second.
- Joints without a range get a velocity command both ways and must then hold.
- Stop during a long move must hold the joint. So must a lost operator
  heartbeat.
- A screen passes when every check does.

PR2's shoulders lift at most 30 N·m, less than the outstretched arm needs. Its
home pose is therefore folded.

Before this round ran, PR2's forearm and wrist rolls got a softer speed servo
and, on MuJoCo, rotor inertia. The driven PR2 had shown that they stand still
with the first setting ([why](../r36-pr2-drive-2026-12-26/README.md#first-round)).

These screens show that the joints follow commands. They do not test a task.

## Reproduce

`run_screens.sh [mujoco pybullet isaac]` runs the screens under the physics
lock; `ROBOTS="asset_pr2"` selects profiles. Output goes to
`/workspace/molar/robot_lab_runtime/r36-lab-servos-20261226`.
