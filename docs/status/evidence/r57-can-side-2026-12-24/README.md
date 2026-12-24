# Panda picks a can lying on its side (R5.7, 2026-12-24)

The URDF Franka Panda picks up `pickup_can` (50 mm diameter, 60 g) from
`arm_pick_place_can_side` and places it, still lying, on `place_table`.
Display mode, direct plan, no GUI, judged by simulator truth. Experimental.

| Simulator | Passed | Task time | Distance from the table centre (0.500, 0.250) |
|---|---|---|---|
| MuJoCo | 3/3 | 19.5 s | 2.0-2.1 mm |
| PyBullet | 3/3 | 19.8-19.9 s | 1.4 mm |
| Isaac | 3/3 | 18.2-18.4 s | 0.0-0.6 mm |
| Gazebo | 3/3 | 18.4-18.6 s | 1.3-3.5 mm |

Files: `results/`. `run_all.sh` runs them, `table.py` prints the stages.

## What had to change

1. **Rolling resistance.** In the first round (`superseded/no-rolling-resistance/`,
   0 of 4) nothing stopped the can from rolling
   on the table. The world file now states a rolling
   resistance of 0.5 mm for this can, and each simulator
   gets its own form: MuJoCo `condim 6`, PyBullet `rollingFriction`, PhysX
   angular damping and Gazebo's hydrodynamics plugin with a damping term only.
2. **MuJoCo contacts.** With the default pyramidal friction cone the can slid
   100 mm down the fingers during the carry (`superseded/free-fingers/`). The
   Panda now uses the elliptic cone and `impratio` 10 that robots with
   `grip_joints` already had (`mujoco_grasp_contacts`).
3. **One motor for both fingers in Gazebo.** Fortress has no mimic constraint,
   so the fingers were two free servos and carried a held part sideways by up
   to 20 mm. `robot_lab::CoupledJoints` (`robot_lab_maps/systems/coupled_joints.cc`)
   now drives them from one command and keeps them equal
   (`gazebo_mechanical_coupling`).
4. **Closing must start before it can finish.** Gazebo's fingers stayed at
   their 40 mm limit for about a second after the close command; the runner
   read that as "stopped on the object" and lifted with an open hand. A close
   now needs measured finger travel first.

`superseded/before-close-gate/` holds one PyBullet and one Isaac pass from
before change 4. They are not counted above.

## Other Panda maps after these changes

One run each on Gazebo and MuJoCo: cube, upright can, stepped part, octagonal
mesh foot and arch. 10 of 10 passed (`regression/`, `run_regression.sh`).

## Limits

- In Gazebo the can moves when the open hand arrives around it, before the
  fingers close: it rolled 6-12 mm in the recorded stages and up to 15 mm in a trace,
  until it touched one finger. Closing centres it again. The cause was not
  found; a spurious contact between the finger mesh and the cylinder is only a guess.
- The rolling resistance is a chosen value, not one measured on a real can.
- Three runs from one start pose per simulator. Other can positions, the GUI
  and camera poses were not tested here.
- Other robots with coupled fingers (Stretch 3, the hand benches) do not use
  `gazebo_mechanical_coupling` yet.
