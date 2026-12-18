#!/bin/bash
# V4 terrain nav, first fix round: terrain scan filter + plane stance; Go2 Isaac generated_hills seed 1 and flat nav_obstacle seed 1.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=robot_lab_runtime/v4-terrain-nav-20261218/fix1; export ROS_DOMAIN_ID=117
exec 9>robot_lab_runtime/physics-qualification.lock; flock -w 14400 9
cd $HERE
grep -q terrain_scan_filter src/robot_lab_bringup/launch/simulated_robot.launch.py || python3 /workspace/molar/.tmp/claude-1000/-workspace-molar-ros-ws-bumperbot-ws/7b33972f-1908-4335-b9c0-2b5aaf81d855/scratchpad/terrain_nav/patch_launch.py src/robot_lab_bringup/launch/simulated_robot.launch.py > $RUN/patch.log 2>&1 || { echo patchfail >> $RUN/done.txt; exit 1; }
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1
colcon --log-base $RUN/build-log build --symlink-install --packages-select robot_lab_algorithms robot_lab_bringup > $RUN/build.log 2>&1 || { echo buildfail >> $RUN/done.txt; exit 1; }
source install/setup.bash
cell() { # sim robot map seed
  local name=$2_$1_$3_seed$4
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $4" EXTRA_BAG_TOPICS="/scan /scan_raw /cmd_vel"     timeout --signal=INT 1800 scripts/sim_nav_mission.sh $1 $2 $3 $RUN/$name.json > $RUN/$name.txt 2>&1
  echo "$name exit=$?" >> $RUN/done.txt
}
cell isaac unitree_go2 generated_hills 1
cell isaac unitree_go2 nav_obstacle 1
echo ALLDONE >> $RUN/done.txt
