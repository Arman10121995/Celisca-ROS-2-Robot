# R9.1 / V13: clean-host reproduction at the current revision (December 9, 2026)

**Status: passed at `41cd4d97`.**
`scripts/clean_host_reproduction.sh HEAD` rebuilt the workspace from scratch
in a fresh container and ran every check. The last clean-host run, at
`e3821b8` on October 19, was 591 commits earlier.

**What the container starts from.** The official ROS 2 Humble image,
dependencies from the package manifests only (rosdep), and the pinned
Python packages in `docker/clean_host/requirements.txt`. Nothing comes from
this host's install tree, caches or user site.

| Step | Result |
|---|---|
| Image | `ros:humble-ros-base-jammy` `sha256:860e5379…`, linux/arm64 ([image.txt](image.txt)) |
| Dependencies | rosdep installed 163 ROS packages ([list](rosdep-installed-ros-packages.txt)); pip as pinned ([pip-freeze.txt](pip-freeze.txt)) |
| Build | **25 packages finished** in 2 min 26 s inside the image ([tail](colcon-build-tail.log)); the whole image took 20 min |
| Fast test tier | **1535 passed, 51 skipped** in 3 min 20 s ([tail](fast-tier-tail.log)) |
| MuJoCo mission | **passed**: detour goal 0.096 m and near-obstacle goal 0.099 m from truth ([report](mujoco_bumperbot_nav_obstacle.json)) |
| Gazebo mission | **passed**: 0.082 m and 0.119 m; stopped 0.42 s after the cancel ([report](gazebo_bumperbot_nav_obstacle.json)) |
| Isaac mission | **passed**: 0.058 m and 0.095 m ([report](isaac_bumperbot_nav_obstacle.json)) |
| Golden comparison | **all 25 accuracy figures identical** between container and host ([golden_comparison.json](golden_comparison.json)) |
| Wall time | 36 min in all ([result.json](result.json)) |

**The missions.** Each is `scripts/sim_nav_mission.sh <sim> bumperbot
nav_obstacle`, run inside the container and judged against simulator
truth: a detour goal, cancel and stop, resume, and a near-obstacle goal.

**The golden comparison.** The seeded R7.2 perception benchmark ran from
the same archive in the container and on the host. Every accuracy figure
was then compared, leaving out timings.

## What this adds to October

- **Current revision.** The October runs predate December's work: the gait,
  drone, marine, fleet and MOLAR changes, the new maps, and the snake,
  hexapod and TIAGo changes.
- **Dependencies.** Every dependency still resolves from the manifests, and
  all three simulators run headless in the container.

## Limits

- **Same hardware.** The container isolates software state; the hardware
  is the same Jetson (linux/arm64, the same kernel). Another machine type or
  a desktop GPU was not tried.
- **Isaac and PX4.** They are installed outside the workspace. Isaac runs
  through the host's Isaac installation; PX4 was not part of this run.
- **Optional tools.** The heavy Python tools (torch, open3d, pymeshlab) are
  not in the image, as in October.
- **V13's other parts.** It also asks for seven comparison tutorials and a
  release matrix. Those are tracked separately; this run covers the
  clean-host reproduction.

## Reproduce

```bash
flock /workspace/molar/robot_lab_runtime/physics-qualification.lock scripts/clean_host_reproduction.sh HEAD
```

Logs, the build context and the container workspace are on the SSD under
`robot_lab_runtime/clean_host/41cd4d97`. Their hashes are in
`runtime-sha256.txt`; the build context and workspace copy are left out.
