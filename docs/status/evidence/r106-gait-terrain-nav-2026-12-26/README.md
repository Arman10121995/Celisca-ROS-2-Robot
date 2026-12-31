# Multi-leg saved-map goals on uneven ground (R10.6)

**State on December 27, 2026: 10 of 20 cases passed in the first full round.**
MuJoCo passed 5 of 5, Isaac 3 of 5, Gazebo 2 of 5 and PyBullet 0 of 5. The
causes found on Isaac, Gazebo and PyBullet are corrected in the code. In the
third round 20 of 23 map acquisitions and 18 of those 20 navigations passed
([review](../repeats-2026-12-29/README.md)). Implemented, experimental.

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

## Second round, December 27

All 20 cases ran. Reports are in [round2](round2/). For the passed cases the
table gives the error in position and heading; the limits are 0.15 m and
0.15 rad.

| Room | Robot | MuJoCo | Isaac | Gazebo | PyBullet |
|---|---|---|---|---|---|
| 8 mm | hexapod | 0.098 m, 0.030 rad | 0.091 m, 0.042 rad | **failed**, goal timed out | **failed**, goal timed out |
| 8 mm | octopod | 0.086 m, 0.006 rad | 0.072 m, 0.028 rad | 0.060 m, 0.016 rad | **failed**, mapping timed out |
| 8 mm | centipede | 0.073 m, 0.144 rad | 0.101 m, 0.135 rad | **failed**, goal timed out | **failed**, mapping timed out |
| 40 mm | octopod | 0.060 m, 0.015 rad | **failed**, did not start | 0.087 m, 0.059 rad | **failed**, mapping timed out |
| 40 mm | centipede | 0.085 m, 0.054 rad | **failed**, did not start | **failed**, goal timed out | **failed**, mapping timed out |

The centipede passed the 8 mm room with little margin in heading. The faults of
the first round did not return: the centipede finished its mapping walk,
PyBullet armed, and the passed cases ended at most 0.101 m from the goal.

`progress.txt` says `exit=0` for every line. That only means the script
finished; the reports hold the results.

**Isaac, 40 mm.** Both robots were refused at the start: "Initial PhysX gait
support is too uneven". The robot was spawned with its feet inside the relief, and five physics steps
ran before the check, which pushed the legs apart. The robot now starts 0.10 m
higher until the check has run. The 4 cm limit is unchanged.

**Gazebo, hexapod.** Its saved map was read turned by 90°. On Gazebo this
robot's odometry starts at −90°, and the map archive did not store that start
heading. The archive now stores it. Earlier flat-floor goals had the same fault
([note](../r106-gait-isaac-rate-2026-12-08/README.md)).

**Gazebo, centipede.** The simulation ran at 0.16 times real time, and Nav2
slowed the robot down over the whole last metre. The walkers now slow down over
the last 0.2 m. This may not be enough within 600 s. The time limit stays.

**PyBullet.** It ran at 0.06 times real time on relief, against 0.36 to 0.69 on
flat floors. The cause was not the robot. The lab puts the ground plane, the
relief and the walls in the world as separate static bodies, and the gait
plant's collision filter let them collide with each other. Bullet then searched
the relief's triangles against the plane and the walls in every step. Static
bodies now have a collision group of their own and only meet the robot and
loose objects. One 1 ms physics step of a standing robot, timed in the rooms:

| Room | Robot | Before | After |
|---|---|---|---|
| 8 mm | hexapod | 14.8 ms | 0.33 ms |
| 8 mm | octopod | 14.8 ms | 0.58 ms |
| 40 mm | octopod | 15.8 ms | 0.47 ms |
| 40 mm | centipede | 16.2 ms | 1.00 ms |

Before, there were 68 contacts between static bodies; now there are none. The
number of robot contacts and the standing height did not change. These are step
times without ROS, sensors or cameras, so the full simulation will be slower.
An earlier measurement ([`pybullet-step-cost.json`](step_cost/pybullet-step-cost.json))
had only the relief under the robot, and there a step cost 0.4 to 1.3 ms with or
without relief.

## Third round

The result is in the [December 29 review](../repeats-2026-12-29/README.md). The plan was:

`FLAT=3 run_all.sh mujoco gazebo isaac` repeats those 15 cases with the three
corrections, then three saved-map goals of the hexapod on Gazebo's flat floor.
The pass limits and time limits are unchanged, and every case counts. The five
PyBullet cases follow with `run_all.sh pybullet`.

## Reproduce

`run_all.sh [mujoco pybullet gazebo isaac]` runs the rounds under the physics
lock. Output goes to `/workspace/molar/robot_lab_runtime/r106-gait-terrain-nav-20261227-r3`.

`static_contacts.py <empty folder> <old gait_plant.py>` repeats the step-time
table ([data](step_cost/static-contacts.json)). The old file comes from
`git show 05f4221c:src/robot_lab_pybullet/python/robot_lab_pybullet/gait_plant.py`.
