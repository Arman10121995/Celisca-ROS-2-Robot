#!/bin/bash
# Spot and ANYmal B/C with NVIDIA's Isaac Lab policies: three rounds each on the GUI's own input topic, then
# ROS-free command tracking.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r36-isaaclab-policies-20261223; mkdir -p $R $D/results
L=/workspace/molar/robot_lab_runtime/physics-qualification.lock
ROBOTS="policy_isaaclab_spot policy_isaaclab_anymal_b policy_isaaclab_anymal_c"
for round in 1 2 3; do
  for robot in $ROBOTS; do
    name=$robot-$round
    flock -w 28800 $L timeout -k 60 900 python3 scripts/screen_native_counterpart.py --robot $robot \
      --output $R/$name > $R/$name.log 2>&1
    echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $R/$name/summary.json $D/results/screen-$name.json
  done
done
flock -w 28800 $L timeout -k 60 3600 python3 $D/track_native.py /workspace/molar/robot_lab_runtime/external_assets \
  $ROBOTS > $D/results/tracking.txt 2> $R/tracking.log
echo "tracking exit=$? $(date -Is)" >> $D/progress.txt
echo ALLDONE >> $D/progress.txt
