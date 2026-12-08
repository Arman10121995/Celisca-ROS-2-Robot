#!/bin/bash
# Gazebo hexapod saved-map goal, three runs, after the gait_initial_pose fix (the first repeat, gazebo-hexapod-1,
# started AMCL 90 deg off). Unit tests of the node first, under the lock.
set -u
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null
export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
P=docs/status/evidence/r106-gait-isaac-rate-2026-12-08/progress.txt
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock $LOCK python3 -m pytest -q src/robot_lab_utils/test/test_gait_initial_pose.py \
  > /workspace/molar/robot_lab_runtime/r106-gait-isaac-rate-20261208/initial-pose-tests.log 2>&1
status=$?; echo "initial-pose-tests exit=$status" >> $P; [ $status = 0 ] || exit 1
for i in 1 2 3; do
  out=/workspace/molar/robot_lab_runtime/r106-gait-isaac-rate-20261208/gazebo-hexapod-fixed-$i
  [ -e "$out" ] && continue
  flock $LOCK python3 scripts/qualify_gait_saved_map.py --output "$out" --simulator gazebo --timeout 600 --robots hexapod_ros2
  echo "gazebo-hexapod-fixed-$i exit=$?" >> $P
done
echo "gazebo ALLDONE" >> $P
