#!/bin/bash
# In the first slip round the model without slip had turned itself against an
# obstacle before the straight phase and stood still. Straight and reverse
# again, straight from the spawn pose, for no slip and the chosen 0.001.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
E=$PWD/docs/status/evidence/v13-failing-cells-2026-12-26
STORE=$ROBOT_LAB_RUNTIME_ROOT
R=$STORE/v13-failing-cells-20261226/husky_slip
exec 9>$STORE/physics-qualification.lock; flock 9
{ git rev-parse HEAD; sha256sum $E/husky_slip_*.py; } > $R/revision_straight.txt
for slip in 0 0.001; do
  ROBOT_LAB_RUNTIME_ROOT=$R/roots/$slip MODE=slam CHECKER=$E/husky_slip_straight.py timeout --signal=INT --kill-after=60 900 \
    scripts/sim_drive_check.sh gazebo asset_husky nav_obstacle $R/straight_$slip.json \
    allow_experimental_assets:=true 9>&- < /dev/null
  echo "straight_$slip exit=$? $(date -Is)" | tee -a $R/progress.txt
  sleep 5
done
echo ALLDONE
