#!/bin/bash
# Second B2 round on the corrected map, with its AMCL settings for this map and the leg-odometry fix
# (predeclared; all runs count). Seeds 1-6 on MuJoCo and on Isaac. Records what the odometry replay needs.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117 EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /amcl_pose /joint_states /imu/out"
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/b2_amcl_odometry}
mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $R/revision.txt
nice colcon build --symlink-install --packages-select robot_lab_localization > $R/build.log 2>&1 9>&- &&
  nice colcon build --packages-select robot_lab_algorithms >> $R/build.log 2>&1 9>&- || { echo BUILDFAILED; exit 1; }
OVERLAY=install/robot_lab_localization/share/robot_lab_localization/config/robots/unitree_b2/nav_obstacle.yaml
ODOMETRY=install/robot_lab_algorithms/lib/python3.10/site-packages/robot_lab_algorithms/leg_odometry.py
[ -f $OVERLAY ] || { echo "overlay not installed"; exit 1; }
cmp $ODOMETRY src/robot_lab_algorithms/robot_lab_algorithms/leg_odometry.py || { echo "leg odometry not installed"; exit 1; }
sha256sum $OVERLAY $ODOMETRY >> $R/revision.txt
for cell in mujoco:{1..6} isaac:{1..6}; do
  n=unitree_b2_${cell%:*}_nav_obstacle_seed${cell#*:}
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed ${cell#*:} --body 1.10 0.50" timeout --signal=INT 1800 \
    scripts/sim_nav_mission.sh ${cell%:*} unitree_b2 nav_obstacle $R/$n.json > $R/$n.txt 2>&1 9>&- < /dev/null
  echo "$n exit=$? $(date -Is)" | tee -a $R/progress.txt
done
echo ALLDONE
