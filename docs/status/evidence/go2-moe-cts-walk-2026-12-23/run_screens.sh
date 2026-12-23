#!/bin/bash
# go2_moe_cts through the drive phases of the r52-go2-policy-2026-12-23 round (its himloco and r3 rows are the comparison).
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; export ROS_DOMAIN_ID=117
P=/workspace/molar/robot_lab_runtime/go2-rl-lab-policy/go2_moe_cts
for sim in mujoco isaac gazebo; do
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock env MODE=loc WARMUP=10 ODOM=/odom/ground_truth \
    timeout -k 60 900 scripts/sim_drive_check.sh $sim unitree_go2 nav_empty $D/results/$sim-moe-cts.json legged_policy:=$P
  echo "$sim moe-cts exit=$? $(date -Is)" >> $D/progress.txt
done
