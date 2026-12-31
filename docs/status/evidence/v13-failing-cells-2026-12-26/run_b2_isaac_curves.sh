#!/bin/bash
# B2 on Isaac again, seeds 1-6, now planning forward curves with its real footprint (predeclared; all runs count).
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117 EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /amcl_pose /joint_states /imu/out"
R=/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/b2_isaac_curves; mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; git status --short; sha256sum install/robot_lab_robots/share/robot_lab_robots/config/robots.yaml; } > $R/revision.txt
grep -q "no_spin_in_place: \[mujoco, isaac\]" install/robot_lab_robots/share/robot_lab_robots/config/robots.yaml || { echo "setting not installed"; exit 1; }
for seed in 1 2 3 4 5 6; do
  n=unitree_b2_isaac_nav_obstacle_seed$seed
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --body 1.10 0.50" timeout --signal=INT 1800 \
    scripts/sim_nav_mission.sh isaac unitree_b2 nav_obstacle $R/$n.json > $R/$n.txt 2>&1 9>&- < /dev/null
  echo "$n exit=$? $(date -Is)" | tee -a $R/progress.txt
done
echo ALLDONE
