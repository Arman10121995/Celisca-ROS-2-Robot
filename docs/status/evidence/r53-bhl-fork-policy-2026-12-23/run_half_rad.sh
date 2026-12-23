#!/bin/bash
# The same three policies at the fork's own turn command: held +/-0.5 rad/s, and 0.25 m/s with 0.5 rad/s, 10 s each.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
P=/workspace/molar/robot_lab_runtime/bhl-fork-policy; R=/workspace/molar/robot_lab_runtime/r53-bhl-fork-20261223
for p in ${POLICIES:-f3_v1 f1_v1 vendor}; do
  O=$R/half-$p; mkdir -p $O; [ $p = vendor ] && A= || A="--policy-dir $P/$p"
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout -k 60 1200 python3 $D/screen_half_rad.py --out $O $A
  echo "half-$p exit=$? $(date -Is)" >> $D/progress.txt
  mkdir -p $D/results; cp $O/summary.json $D/results/half-$p.json
done
