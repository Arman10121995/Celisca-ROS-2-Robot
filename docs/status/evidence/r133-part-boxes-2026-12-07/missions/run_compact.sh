#!/bin/bash
# R13.3: the November 17 learned-camera zone mission with part-box suppression for compact classes only
# (CONTAINED_CLASSES sock, shoe, pet_waste; cables keep part boxes). Rebuild first, under the lock.
cd /workspace/molar/ros_ws/bumperbot_ws
M=/workspace/molar/robot_lab_runtime/vacuum-learned-mission-20261207b
source scripts/ssd_env.sh >/dev/null 2>&1
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock bash -c "colcon build --packages-select robot_lab_vacuum_cleaning > $M/build.log 2>&1"
echo "build $?" > $M/build.status
source install/setup.bash
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock env ROS_DOMAIN_ID=117 TIMEOUT=2400 scripts/sim_vacuum_mission.sh gazebo oomwoo small_house $M/gazebo_zone_objects_learned4b.json \
  '{"cmd": "start", "edge": false, "mode": "zones", "zones": [[4.0, -3.5, 7.5, -0.5]]}' \
  world_path:=$M/small_house_objects.world vacuum_detector:=learned vacuum_detector_model:=auto \
  vacuum_object_truth:=$M/small_house_objects.objects.json
echo "exit $?" > $M/run.status
