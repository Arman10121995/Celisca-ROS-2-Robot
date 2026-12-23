#!/bin/bash
# The integrated default (packaged f3_v1, its yaw servo and forward scale), three rounds, then arcs, speeds and the vendored policy.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r53-bhl-fork-20261223
screen() { name=$1; shift; O=$R/$name; mkdir -p $O $D/results
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout -k 60 1200 python3 scripts/bhl_policy_screen.py --out $O "$@"
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $O/summary.json $D/results/$name.json; }
for i in 1 2 3; do screen default-$i; done
screen default-arcs --case arc_l=0.25,0.3 --case arc_r=0.25,-0.3 --case v15=0.15,0 --case v35=0.35,0
screen default-vendor --policy-dir vendor --case walk=0.25,0 --case back25=-0.25,0
