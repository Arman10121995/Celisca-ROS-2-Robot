# V13 / R9.2: every documented launch and tool, run (December 25-26, 2026)

**Status: measured as a start-up check, not as missions.** Base revision
`eea5c600` with the changes listed below. The
[December 19 check](../v13-commands-manifests-2026-12-19/README.md) only
compared the documented names with the source; here the commands were run.

## Launch commands

[`scripts/smoke_documented_launches.py`](../../../../scripts/smoke_documented_launches.py)
starts each distinct `ros2 launch` command from the README, the docs and the
tutorials, one at a time and without windows. A launch passes when simulation
time (vehicle odometry for PX4 drones) advances 10 s, Nav2 is active in
`mode:=nav`, no process dies, and nothing is left running 15 s after Ctrl-C.

| Round | Launches | Passed | Failed | Skipped | |
|---|---|---|---|---|---|
| [1](launches-round1.json) | 66 | 45 | 18 | 3 | 16 failures were the check itself being too strict; 2 were wrong documentation |
| [2](launches-round2.json) | 66 | 65 | 1 | 0 | `scan_clusterer` crashed |
| [3](launches-round3.json) | 1 | 1 | 0 | 0 | the crash, fixed |
| [4](launches-round4.json) | 2 | 2 | 0 | 0 | **one pass was false**, see below |
| [5](launches-round5.json) | 4 | 4 | 0 | 0 | after the localizer fix; the logs show `rtabmap` running in the 3D SLAM launch and `amcl` in the AMCL one |

The 16 strict failures of round 1: Gazebo is cleaned up a few seconds after
the launch exits (12), and PX4 flights publish no `/clock` (4). The check now
allows for both. The three skipped commands contain placeholder paths; round
2 ran them with real files.

## Nodes and tools

[`smoke_tools.py`](smoke_tools.py) starts each documented `ros2 run` node for
a few seconds and calls every other documented tool with `--help`. At the
end [89 passed, none failed](tools-final.json), and 7 scripts were not run
because they take no options and would have started work.
The [first pass](tools-first.json) found two retired nodes in the
localization tutorial.

[`perception_live.py`](perception_live.py) runs the six perception nodes for
10 s each against a live Bumperbot and requires output:

| Simulator | Before | Final |
|---|---|---|
| Gazebo | [2/6](perception_before.json) | [6/6](perception2_gazebo.json) |
| MuJoCo | [2/6, no point cloud](perception2_mujoco.json) | [6/6 with the depth converter](perception3_mujoco.json) |
| PyBullet | [2/6, no point cloud](perception2_pybullet.json) | [6/6 with the depth converter](perception3_pybullet.json) |

## What was wrong, and the fix

| Found | Fix |
|---|---|
| `localization:=rtabmap_localization` in `mode:=loc` ran AMCL, while the log said RTAB-Map. Round 4 passed it. The same happened for every localizer or costmap stack that the chosen mode does not start | The launch refuses the choice, the GUI does not offer it, and the tutorial uses `mode:=3d_slam` |
| Both laser detection nodes aborted on their first marker (`Point32` where ROS needs `Point`) | Converted; tested by serializing the message |
| Cloud nodes crashed on, or passed on, the infinite points Gazebo publishes for "no return" | Non-finite points are dropped first |
| The Stretch command in the native-controls tutorial selected the wrong profile | Corrected |
| The perception tutorial used `mode:=nav`, which has no perception stage | Uses `mode:=slam`; says which simulators need the depth converter |
| The localization tutorial named the retired `amcl` and `rgbd_slam_localization` nodes | Replaced by the launches that took over |
| `robot_lab_gui --help` opened the GUI | Prints help |
| `check_documented_commands.py` cut the first letter off the first modified document in its report | Fixed, with a test |
| The aerial swarm reported a normal Ctrl-C as a runtime failure | Exits cleanly |

## Tests

After the changes: bringup 1856 passed and 47 skipped, GUI 277, adapter 581,
registry 286. The algorithm suite (226) passed before the localizer fix,
which does not touch it. The full 66-launch round was not repeated after that
fix; round 5 covers the launches it affects.

## Limits

- A pass shows that the stack comes up and stops cleanly. It does not show
  that a goal is reached, and the check does not confirm which algorithm is
  running: round 4 shows that gap. The launch now rejects that class of
  mistake, but the smoke check itself would still not see a new one.
- Launches ran headless on one Ubuntu/Jetson host, once per round.
- Tools behind `--help` were not exercised beyond their options.
- Release qualification (robot, map, backend and task gaps) stays open.
