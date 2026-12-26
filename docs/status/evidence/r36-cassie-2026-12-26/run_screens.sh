#!/bin/bash
# Cassie: three rounds each on the GUI's own input topic, then ROS-free
# command tracking. Usage: run_screens.sh <profile> ...
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r36-cassie-20261226; mkdir -p $R $D/results
# One lock for the whole round: a case that queued on its own could wait past its limit and never run.
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
for round in 1 2 3; do
  for robot in "$@"; do
    name=$robot-$round
    /usr/bin/grep -q "^$name exit=" $D/progress.txt 2>/dev/null && continue
    timeout -k 60 900 python3 scripts/screen_native_counterpart.py --robot $robot \
      --output $R/$name > $R/$name.log 2>&1 9>&-
    echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $R/$name/summary.json $D/results/screen-$name.json
  done
done
for robot in "$@"; do
  timeout -k 60 3600 python3 $D/track_native.py /workspace/molar/robot_lab_runtime/external_assets \
    $robot > $D/results/tracking-$robot.txt 2> $R/tracking-$robot.log 9>&-
  echo "tracking $robot exit=$? $(date -Is)" >> $D/progress.txt
done
echo ALLDONE >> $D/progress.txt
