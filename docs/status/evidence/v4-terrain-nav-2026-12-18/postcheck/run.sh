#!/bin/bash
# V4 terrain nav, round 3: terrain_localization (surface match owns map->odom, ground returns filtered).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=robot_lab_runtime/v4-terrain-nav-20261218/postcheck; export ROS_DOMAIN_ID=117
exec 9>robot_lab_runtime/physics-qualification.lock; flock -w 14400 9
cd $HERE; source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1
: colcon --log-base $RUN/build-log build --symlink-install --packages-select robot_lab_algorithms robot_lab_localization robot_lab_bringup > $RUN/build.log 2>&1 || { echo buildfail >> $RUN/done.txt; exit 1; }
source install/setup.bash
cell() { # sim robot map seed
  local name=$2_$1_$3_seed$4
  local base=base; [ "$2" = unitree_g1_29dof ] && base=pelvis   # the G1 description is rooted at pelvis
  CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $4" EXTRA_BAG_TOPICS="/scan /scan_raw /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose"     timeout --signal=INT 1800 scripts/sim_nav_mission.sh $1 $2 $3 $RUN/$name.json > $RUN/$name.txt 2>&1
  echo "$name exit=$?" >> $RUN/done.txt
}
for c in ${CELLS:-isaac:unitree_go2:generated_hills:1}; do IFS=: read s r m e <<< "$c"; cell $s $r $m $e; done
echo ALLDONE >> $RUN/done.txt
