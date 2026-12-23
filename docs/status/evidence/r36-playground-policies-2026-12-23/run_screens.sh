#!/bin/bash
# The operator-input walking screen of 2026-11-15 on the five MuJoCo Playground robots, three rounds each.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r36-playground-20261223; mkdir -p $D/results
for round in 1 2 3; do for robot in apollo berkeley_humanoid go1 g1 booster_t1; do
  O=$R/$robot-$round
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout -k 60 900 python3 scripts/screen_native_counterpart.py --robot policy_playground_$robot --output $O > $R/$robot-$round.log 2>&1
  echo "$robot-$round exit=$? $(date -Is)" >> $D/progress.txt; cp $O/summary.json $D/results/screen-$robot-$round.json
done; done
echo ALLDONE >> $D/progress.txt
