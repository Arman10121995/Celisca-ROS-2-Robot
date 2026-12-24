#!/bin/bash
# One G1 fall: run_case.sh <simulator> <tag> <push N> <spawn roll> <spawn pitch>
# The screen starts before the simulator, so it sees the fall itself.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/g1-get-up-20261224; mkdir -p $W
flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 \
  python3 scripts/run_with_launch.py --log $W/$2.launch.log --warmup 3 --launch \
  "robot_model:=unitree_g1_29dof simulator:=$1 mode:=loc map_name:=nav_empty spawn_y:=-3.0 \
   legged_policy:=g1_robomimic_locomotion legged_recovery_policy:=g1_get_up spawn_roll:=$4 spawn_pitch:=$5 \
   go2_perturbation_force_n:=$3 go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2" \
  -- python3 scripts/screen_get_up.py --stand-height 0.76 --seconds 50 --drive 0.3 --out $W/$2.trace.json \
  > $D/results/$2.json 2> $W/$2.err < /dev/null
echo "$2 exit=$? $(date -Is)" >> $D/progress.txt
