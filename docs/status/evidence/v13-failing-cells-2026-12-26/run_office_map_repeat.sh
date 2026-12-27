#!/bin/bash
# Third office round, with the inner table panels in the map (predeclared; all runs count).
# Bumperbot in simple_office: seeds 1-6 on Gazebo, 1-3 on MuJoCo and Isaac, 1 on PyBullet. Records /scan.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117 EXTRA_BAG_TOPICS=/scan
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/office_panels}
mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $R/revision.txt
SHARE=install/robot_lab_maps/share/robot_lab_maps/maps/simple_office/maps
OVERLAY=install/robot_lab_localization/share/robot_lab_localization/config/robots/bumperbot/simple_office.yaml
[ -f $OVERLAY ] || { echo "overlay not installed"; exit 1; }
cmp $SHARE/map.pgm src/robot_lab_maps/maps/simple_office/maps/map.pgm || { echo "map not installed"; exit 1; }
sha256sum $SHARE/map.pgm $OVERLAY >> $R/revision.txt
for cell in gazebo:{1..6} mujoco:{1..3} pybullet:1 isaac:{1..3}; do
  n=${cell%:*}_bumperbot_simple_office_seed${cell#*:}
  CHECK_ARGS="--seed ${cell#*:}" timeout --signal=INT 1800 scripts/sim_nav_mission.sh ${cell%:*} bumperbot simple_office \
    $R/$n.json localization_health:=true 9>&- < /dev/null
  echo "$n exit=$? $(date -Is)" | tee -a $R/progress.txt
done
echo ALLDONE
