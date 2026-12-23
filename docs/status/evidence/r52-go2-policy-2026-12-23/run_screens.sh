#!/bin/bash
# Go2 at its source mass: the vendor go2_himloco policy and the lab-trained go2_walk_r3, same drive phases.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null
export ROS_DOMAIN_ID=117
OUT=/workspace/molar/robot_lab_runtime/go2-policy-20261223
R3=$PWD/docs/status/evidence/training-2026-10-19/go2_walk_r3/policy
HIM=$PWD/src/robot_lab_adapter/policies/rl_sar/go2_himloco
for sim in mujoco isaac gazebo; do
  odom=/odom/ground_truth
  for p in r3 himloco; do
    dir=$R3; [ $p = himloco ] && dir=$HIM
    flock /workspace/molar/robot_lab_runtime/physics-qualification.lock env MODE=loc WARMUP=10 ODOM=$odom \
      timeout -k 60 900 scripts/sim_drive_check.sh $sim unitree_go2 nav_empty $OUT/$sim-$p.json legged_policy:=$dir
    echo "$sim $p exit $?" >> $OUT/progress.txt
  done
done
echo SCREENSDONE >> $OUT/progress.txt
