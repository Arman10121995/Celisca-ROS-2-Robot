#!/bin/bash
# Gazebo hexapod saved-map goal, three more runs, with the telemetry recorder also summarizing the relay's filtered
# /gait/scan (nearest range): do the legs' own returns reach AMCL? (the third fixed run's AMCL jumped 1.2 m).
set -u
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null
export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
P=docs/status/evidence/r106-gait-isaac-rate-2026-12-08/progress.txt
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
[ -s /workspace/molar/robot_lab_runtime/r106-gait-isaac-rate-20261208/diag-build.log ] || flock $LOCK colcon build --packages-select robot_lab_benchmark > /workspace/molar/robot_lab_runtime/r106-gait-isaac-rate-20261208/diag-build.log 2>&1
echo "diag-build exit=$?" >> $P
set +u; source install/setup.bash; set -u
for i in 1 2 3; do
  out=/workspace/molar/robot_lab_runtime/r106-gait-isaac-rate-20261208/gazebo-hexapod-diag-$i
  [ -e "$out" ] && continue
  flock $LOCK python3 scripts/qualify_gait_saved_map.py --output "$out" --simulator gazebo --timeout 600 --robots hexapod_ros2
  echo "gazebo-hexapod-diag-$i exit=$?" >> $P
done
echo "diag ALLDONE" >> $P
