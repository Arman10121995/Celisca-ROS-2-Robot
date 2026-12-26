#!/bin/bash
# ToddlerBot 2XM with the 2XC's policy: three rounds on the GUI's own input topic, then ROS-free tracking
# of both robots with the tracker of the December 24 round.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r36-toddlerbot-2xm-20261226; mkdir -p $R $D/results
# One lock for the whole round: a case that queued on its own could wait past its limit and never run.
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
for round in 1 2 3; do
  name=policy_toddlerbot_2xm-$round
  /usr/bin/grep -q "^$name exit=" $D/progress.txt 2>/dev/null && continue
  timeout -k 60 900 python3 scripts/screen_native_counterpart.py --robot policy_toddlerbot_2xm \
    --output $R/$name > $R/$name.log 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $R/$name/summary.json $D/results/screen-$name.json
done
for robot in policy_toddlerbot_2xm policy_toddlerbot_2xc; do
  timeout -k 60 3600 python3 docs/status/evidence/r36-last-walkers-2026-12-24/track_native.py \
    /workspace/molar/robot_lab_runtime/external_assets $robot > $D/results/tracking-$robot.txt 2> $R/tracking-$robot.log 9>&-
  echo "tracking $robot exit=$? $(date -Is)" >> $D/progress.txt
done
echo ALLDONE >> $D/progress.txt
