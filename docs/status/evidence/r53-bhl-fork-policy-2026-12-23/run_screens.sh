#!/bin/bash
# Vendor, f1_v1 and f3_v1 BHL policies: walk 0.25 m/s and held +/-0.3 rad/s turns in MuJoCo, 10 s each.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
P=/workspace/molar/robot_lab_runtime/bhl-fork-policy; R=/workspace/molar/robot_lab_runtime/r53-bhl-fork-20261223
for round in ${ROUNDS:-1}; do for p in ${POLICIES:-f3_v1 f1_v1 vendor}; do
  O=$R/$p-$round; mkdir -p $O; [ $p = vendor ] && A= || A="--policy-dir $P/$p"
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout -k 60 1200 python3 scripts/bhl_policy_screen.py --out $O $A
  echo "$p-$round exit=$? $(date -Is)" >> $D/progress.txt
  mkdir -p $D/results; cp $O/summary.json $D/results/$p-$round.json
done; done
