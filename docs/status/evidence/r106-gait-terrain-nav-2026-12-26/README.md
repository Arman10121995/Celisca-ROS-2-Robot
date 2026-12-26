# Multi-leg saved-map goals on uneven ground (R10.6)

No result yet. The rounds are queued, and the first MuJoCo round is running.
Implemented, experimental.

The gait adapts each foot to the measured ground, but no multi-leg robot had
mapped and navigated on relief. The open relief worlds gave the lidar nothing
to map. The two worlds here put the same relief in a 6 m walled room with four
boxes.

| World | Relief | Robots |
|---|---|---|
| `gait_low_relief_room` | 8 mm | hexapod, octopod, centipede |
| `gait_rough_relief_room` | 40 mm | octopod, centipede |

The hexapod is left out of the 40 mm room, because its gait refuses relief
above ±7.5 mm.

- Simulators: MuJoCo, PyBullet, Gazebo and Isaac. That makes 20 cases, one run
  each. Isaac steps its physics at 250 Hz.
- Each case has two launches. The robot first walks 0.2 m with SLAM and saves
  the map. A new launch then loads that map and sends one Nav2 goal 0.5 m ahead.
- Terrain mode is on before the gait arms.
- A case passes when the robot settles within 0.15 m and 0.15 rad of the goal
  by simulator truth.
- Time limits: 300 s for mapping and 600 s for the goal, 920 s on Isaac. A
  timeout counts as a failure.

One run per case shows whether it can work, not how often it does.

## Reproduce

`run_all.sh [mujoco pybullet gazebo isaac]` runs the rounds under the physics
lock. Output goes to `/workspace/molar/robot_lab_runtime/r106-gait-terrain-nav-20261226`.
