#!/bin/bash
# How much sideways wheel slip makes Husky turn about its centre on Gazebo?
# Each value gets its own copy of the model behind a linked runtime root; the
# installed robot is not changed. 0 repeats the present behaviour through the
# same path and 0.02 is far above the model's range, so a setting that does
# nothing would show.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
E=$PWD/docs/status/evidence/v13-failing-cells-2026-12-26
STORE=$ROBOT_LAB_RUNTIME_ROOT
R=$STORE/v13-failing-cells-20261226/husky_slip; mkdir -p $R/roots
exec 9>$STORE/physics-qualification.lock; flock 9
{ git rev-parse HEAD; sha256sum $E/husky_slip_*.py; } > $R/revision.txt
for slip in 0 0.0003 0.0006 0.001 0.002 0.02; do
  root=$R/roots/$slip; [ -e $root ] && { echo "$root exists"; exit 1; }
  python3 $E/husky_slip_store.py $STORE $root $slip || exit 1
  ROBOT_LAB_RUNTIME_ROOT=$root MODE=slam CHECKER=$E/husky_slip_probe.py timeout --signal=INT --kill-after=60 900 \
    scripts/sim_drive_check.sh gazebo asset_husky nav_obstacle $R/slip_$slip.json \
    allow_experimental_assets:=true 9>&- < /dev/null
  echo "slip_$slip exit=$? $(date -Is)" | tee -a $R/progress.txt
  sleep 5
done
echo ALLDONE
