#!/bin/bash
# f3_v1 with the yaw servo: two more rounds of walk and +/-0.3 rad/s, arcs and +/-0.5, then its walking speed curve.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
P=/workspace/molar/robot_lab_runtime/bhl-fork-policy; R=/workspace/molar/robot_lab_runtime/r53-bhl-fork-20261223
screen() { name=$1; shift; O=$R/$name; mkdir -p $O $D/results
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout -k 60 1200 python3 scripts/bhl_policy_screen.py --out $O --policy-dir $P/f3_v1 --launch-arg bhl_enable_yaw_servo:=true "$@"
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $O/summary.json $D/results/$name.json; }
screen servo4-f3_v1-2
screen servo4-f3_v1-3
screen servo4-arcs-f3_v1 --case arc_l=0.25,0.3 --case arc_r=0.25,-0.3 --case p50=0,0.5 --case n50=0,-0.5
screen servo4-speeds-f3_v1 --case v35=0.35,0 --case v50=0.5,0 --case back25=-0.25,0
