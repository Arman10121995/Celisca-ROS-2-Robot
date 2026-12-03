#!/bin/bash
# V4: the forward-arc recovery steps clear before replanning. The 11-22 legged Nav2 mission (nav_obstacle, goals
# within 0.30 m of truth, heading unchecked) for Go2 on Gazebo, MuJoCo and Isaac, seeds 1-3, plus a Bumperbot smoke run.
# Recorded with the robot_lab EscapeOnHeading plugin (back away 0.3 m, else forward 0.3 m); it was then replaced by
# Nav2's BackUp/DriveOnHeading, which it matched in every run (the start pose was never in collision), so this
# script now reproduces with the committed tree (README).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v4-escape-recovery-20261203
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
cell() { # sim robot seed base
  local out="$RUN/${1}_${2}_seed${3}_nav_obstacle.json"
  [ -s "$out" ] || CHECK_ARGS="--base $4 --max-yaw-error-deg ${5:-0} --seed $3" flock -w 3600 "$LOCK" \
    timeout --signal=INT 1800 "$HERE/scripts/sim_nav_mission.sh" "$1" "$2" nav_obstacle "$out" > "$out.run.log" 2>&1
  echo "$1 $2 seed$3 exit=$?" >> "$DIR/progress.txt"; sleep 3; }
cell gazebo unitree_go2 1 base
cell mujoco bumperbot 1 base_footprint 15
for seed in 1 2 3; do for sim in gazebo mujoco isaac; do cell $sim unitree_go2 $seed base; done; done
echo ALLDONE >> "$DIR/progress.txt"
