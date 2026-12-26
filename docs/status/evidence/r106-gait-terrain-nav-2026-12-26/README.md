# Multi-leg saved-map goals on uneven ground (R10.6)

The first round was stopped after 10 of its 20 cases, because it had shown two
faults that would have failed most of the others. The octopod passed both
MuJoCo rooms. Everything else that ran failed. Three changes were made and the
full round is queued again. Implemented, experimental.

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

## First round, December 26

| Simulator | Room | Robot | Mapping | Goal |
|---|---|---|---|---|
| MuJoCo | 8 mm | hexapod | passed | failed, stopped 0.158 m short |
| MuJoCo | 8 mm | octopod | passed | passed, 0.131 m short |
| MuJoCo | 8 mm | centipede | failed after 0.2 m | not run |
| MuJoCo | 40 mm | octopod | passed | passed |
| MuJoCo | 40 mm | centipede | failed | not run |
| PyBullet | both | all five cases | refused to arm | not run |

Gazebo was stopped during its first mapping run and Isaac never started. The
reports are in [round1](round1/).

**Centipede.** Its trunk has six segments, and each foot's ground height was
measured against its own segment. When the trunk pitched slightly, level ground
read as a ramp. The feet followed the ramp, which pitched the trunk further. On
8 mm relief the foot offsets grew from ±6 mm to ±30 mm in eight seconds and the
tilt from 0.014 to 0.066 rad. The gait then stopped itself at its reach limit.
All feet now share the mean height of the trunk segments. The hexapod and
octopod have a one-piece trunk and are not affected.

**PyBullet.** The test armed the gait 0.2 s after spawn, while the robot was
still dropping its 2 mm onto the ground and a quarter to a third of the feet
were loaded. The gait asks for half. The test now waits for one simulated
second and half the feet loaded, as the open-relief test already did. It also
ends at once when the gait stops itself during mapping.

**Goals.** Nav2 stops at the near edge of its goal tolerance, which was 0.10 m.
Earlier flat-floor goals also ended 0.09 to 0.13 m short. The walkers now use
0.05 m. The pass limit is still 0.15 m.

## Reproduce

`run_all.sh [mujoco pybullet gazebo isaac]` runs the rounds under the physics
lock. Output goes to `/workspace/molar/robot_lab_runtime/r106-gait-terrain-nav-20261226-r2`.
