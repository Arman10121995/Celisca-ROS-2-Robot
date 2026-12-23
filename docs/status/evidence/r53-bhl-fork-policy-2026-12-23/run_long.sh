#!/bin/bash
# The integrated default held for 60 s (walk and turns), and reverse, which the network barely follows.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r53-bhl-fork-20261223
screen() { name=$1; shift; O=$R/$name; mkdir -p $O
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout -k 60 3600 python3 scripts/bhl_policy_screen.py --out $O "$@"
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $O/summary.json $D/results/$name.json; }
screen default-60s --hold 60
screen default-back --case back25=-0.25,0
