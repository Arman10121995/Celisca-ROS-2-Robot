#!/bin/bash
# R13.3: the learned-camera zone mission at the current revision with part-box suppression off (baseline, as on
# November 17) and on again (compact classes, a second sample). Rebuild first, under the lock.
cd /workspace/molar/ros_ws/bumperbot_ws
M=/workspace/molar/robot_lab_runtime/vacuum-learned-mission-20261207c
source scripts/ssd_env.sh >/dev/null 2>&1
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock bash -c "colcon build --packages-select robot_lab_vacuum_cleaning > $M/build.log 2>&1"
echo "build $?" > $M/build.status
source install/setup.bash
for cover in -1 0.6; do
  flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock env ROS_DOMAIN_ID=117 TIMEOUT=2400 scripts/sim_vacuum_mission.sh gazebo oomwoo small_house $M/gazebo_zone_objects_learned_cover$cover.json \
    '{"cmd": "start", "edge": false, "mode": "zones", "zones": [[4.0, -3.5, 7.5, -0.5]]}' \
    world_path:=$M/small_house_objects.world vacuum_detector:=learned vacuum_detector_model:=auto \
    vacuum_object_truth:=$M/small_house_objects.objects.json vacuum_detector_contained_cover:=$cover
  echo "cover $cover exit $?" >> $M/run.status
done
echo ALLDONE >> $M/run.status
