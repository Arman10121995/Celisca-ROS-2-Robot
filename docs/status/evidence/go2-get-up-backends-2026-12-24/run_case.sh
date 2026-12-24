#!/bin/bash
# One Go2 fall: run_case.sh <simulator> <tag> <push N> <spawn roll>
# The push throws the robot 5 to 10 m along +y, so it starts at y -4.5 to leave room for the walk before the wall.
# The screen starts before the simulator, so it sees the fall itself.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
R=${ROUND:-results}; W=/workspace/molar/robot_lab_runtime/go2-get-up-backends-20261224/$R; mkdir -p $W $D/$R
flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 \
  python3 scripts/run_with_launch.py --log $W/$2.launch.log --warmup 3 --launch \
  "robot_model:=unitree_go2 simulator:=$1 mode:=loc map_name:=nav_empty spawn_y:=-4.5 legged_recovery_policy:=go2_get_up \
   spawn_roll:=$4 go2_perturbation_force_n:=$3 go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2" \
  -- python3 scripts/screen_get_up.py --stand-height 0.32 --seconds 40 --drive 0.3 --out $W/$2.trace.json \
  > $D/$R/$2.json 2> $W/$2.err < /dev/null
echo "$R $2 exit=$? $(date -Is)" >> $D/progress.txt
