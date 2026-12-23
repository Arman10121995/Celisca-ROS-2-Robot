#!/bin/bash
# P9 on MuJoCo: measured missions repeated at the source mass (vacuum V1, wheeled Nav2 V2, legged Nav2 V4).
HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=/workspace/molar/robot_lab_runtime/p9-mujoco-mass-20261223/missions; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
SIMS=mujoco "$HERE/docs/status/evidence/v1-vacuum-backends-2026-11-21/run_jobs.sh" "$RUN"
nav() { local out="$RUN/mujoco_$1_$2.json"
  CHECK_ARGS=$3 flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" mujoco "$1" "$2" "$out" > "$out.run.log" 2>&1
  echo "mujoco $1 $2 exit=$?" >> "$RUN/progress.txt"; sleep 3
}
for robot in bumperbot labbot; do nav $robot nav_obstacle; nav $robot nav_maze; done
for robot in unitree_a1 unitree_go2; do nav $robot nav_obstacle "--base base --max-yaw-error-deg 0"; done
nav unitree_b2 nav_obstacle "--base base --max-yaw-error-deg 0 --robot-radius 0.6"
echo MISSIONSDONE >> "$RUN/progress.txt"
