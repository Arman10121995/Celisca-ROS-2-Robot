#!/bin/bash
# f3_v1 between the dead zone and the fork's own command, then +/-0.3 rad/s with the existing yaw servo; 10 s each.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
P=/workspace/molar/robot_lab_runtime/bhl-fork-policy; R=/workspace/molar/robot_lab_runtime/r53-bhl-fork-20261223
screen() { name=$1; shift; O=$R/$name; mkdir -p $O $D/results
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout -k 60 1200 python3 scripts/bhl_policy_screen.py --out $O --policy-dir $P/f3_v1 "$@"
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $O/summary.json $D/results/$name.json; }
screen servo4-f3_v1 --launch-arg bhl_enable_yaw_servo:=true
screen curve-f3_v1 --case p35=0,0.35 --case n35=0,-0.35 --case p40=0,0.4 --case n40=0,-0.4 --case p45=0,0.45 --case n45=0,-0.45
