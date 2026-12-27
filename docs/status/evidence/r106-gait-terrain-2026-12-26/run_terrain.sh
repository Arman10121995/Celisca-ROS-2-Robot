#!/bin/bash
# R10.6: the three multi-leg models on relief, on every simulator.
# Usage: run_terrain.sh [simulator ...]   (default: mujoco pybullet gazebo isaac)
# 8 mm relief for all three; 40 mm for the octopod and centipede, which the hexapod must refuse.
HERE=/workspace/molar/ros_ws/bumperbot_ws; E=$(dirname "$(realpath "$0")")
RUN=${OUT:-/workspace/molar/robot_lab_runtime/r106-gait-terrain-20261226}; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
# The Isaac runtime is installed as a copy: build it, so the walker is lifted clear of the relief before it is measured.
(cd "$HERE" && colcon build --packages-select robot_lab_isaac > "$RUN/build.txt" 2>&1) || { echo "build failed" | tee -a "$RUN/progress.txt"; exit 1; }
git -C "$HERE" rev-parse HEAD > "$RUN/revision.txt"; git -C "$HERE" status --short >> "$RUN/revision.txt"
walk() { local simulator=$1 robot=$2 world=$3 speed=$4 yaw=$5 expect=$6 name=${1}_${2}_$3
  # Outer limit above the probe's own 900 s budget; 9>&-: a leftover process must not keep the lock.
  GAIT_SPEED=$speed GAIT_YAW=$yaw GAIT_EXPECT=$expect GAIT_WALL_BUDGET=900 timeout --signal=INT --kill-after=60 1000 \
    python3 "$E/terrain_probe.py" "$robot" "$simulator" "$world" "$RUN/$name" > "$RUN/$name.txt" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" | tee -a "$RUN/progress.txt"; sleep 5
}
for simulator in ${*:-mujoco pybullet gazebo isaac}; do
  walk "$simulator" hexapod_ros2 gait_low_relief .025 .1 walk
  walk "$simulator" lab_octopod gait_low_relief .045 .12 walk
  walk "$simulator" lab_centipede gait_low_relief .045 .12 walk
  walk "$simulator" lab_octopod gait_rough_relief .045 .12 walk
  walk "$simulator" lab_centipede gait_rough_relief .045 .12 walk
  walk "$simulator" hexapod_ros2 gait_rough_relief .025 .1 refuse
done
echo ALLDONE | tee -a "$RUN/progress.txt"
