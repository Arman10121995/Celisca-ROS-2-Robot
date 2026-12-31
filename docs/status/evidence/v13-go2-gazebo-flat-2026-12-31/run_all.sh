#!/bin/bash
# Go2 flat missions before and after the AMCL settings for this room (predeclared; all runs count).
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/v13-go2-gazebo-flat-2026-12-31
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117 EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /amcl_pose"
R=/workspace/molar/robot_lab_runtime/v13-go2-gazebo-flat-20261231; mkdir -p $R/before $R/after
D=src/robot_lab_localization/config/robots/unitree_go2
I=install/robot_lab_localization/share/robot_lab_localization/config/robots/unitree_go2/nav_obstacle.yaml
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; git status --short; } > $R/revision.txt
round() { # set, simulator, seeds
  local set=$1 sim=$2 seed n; shift 2
  for seed in "$@"; do
    n=unitree_go2_${sim}_nav_obstacle_seed$seed
    CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed" timeout --signal=INT 1800 \
      scripts/sim_nav_mission.sh $sim unitree_go2 nav_obstacle $R/$set/$n.json > $R/$set/$n.txt 2>&1 9>&- < /dev/null
    echo "$set $n exit=$? $(date -Is)" | tee -a $R/progress.txt
  done
}
[ -e $I ] && { echo "setting already installed"; exit 1; }
round before gazebo 1 2 3 4 5 6; round before mujoco 1 2 3
mkdir -p $D && cp $E/nav_obstacle.yaml $D/ && colcon build --packages-select robot_lab_localization > $R/build.log 2>&1 9>&-
cmp -s $E/nav_obstacle.yaml $I || { echo "setting not installed"; exit 1; }
round after gazebo 1 2 3 4 5 6; round after mujoco 1 2 3
echo ALLDONE | tee -a $R/progress.txt
