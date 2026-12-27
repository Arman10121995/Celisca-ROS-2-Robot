#!/bin/bash
# R10.6: map a walled relief room with each multi-leg model, then reach a Nav2 goal on the saved map.
# Usage: run_all.sh [simulator ...]   (default: mujoco pybullet gazebo isaac)
# 8 mm relief for all three models; 40 mm for the octopod and centipede (the hexapod's gait refuses it).
HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=${OUT:-/workspace/molar/robot_lab_runtime/r106-gait-terrain-nav-20261227-r3}; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
# The workload node and the Isaac bridge are copied installs, so rebuild them before the first launch.
(cd "$HERE" && colcon build --packages-select robot_lab_benchmark robot_lab_isaac) > "$RUN/build.txt" 2>&1 9>&- || { echo "build failed"; exit 1; }
git -C "$HERE" rev-parse HEAD > "$RUN/revision.txt"; git -C "$HERE" status --short >> "$RUN/revision.txt"
round() { local simulator=$1 world=$2 name=${1}_$2; shift 2; local options=(--timeout 600 --map-timeout 300)
  case $simulator in
    isaac) options=(--timeout 920 --launch-arg physics_rate:=250.);;
  esac
  # 9>&-: a leftover process must not keep the lock.
  python3 "$HERE/scripts/qualify_gait_saved_map.py" --output "$RUN/$name" --simulator "$simulator" --map "$world" \
    --terrain --robots "$@" "${options[@]}" > "$RUN/$name.txt" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" | tee -a "$RUN/progress.txt"; sleep 5
}
for simulator in ${*:-mujoco pybullet gazebo isaac}; do
  round "$simulator" gait_low_relief_room hexapod_ros2 lab_octopod lab_centipede
  round "$simulator" gait_rough_relief_room lab_octopod lab_centipede
done
# FLAT=3: also repeat the Gazebo hexapod on the flat floor, whose saved maps were read turned by 90 degrees until 12-27.
for ((run = 1; run <= ${FLAT:-0}; run++)); do
  python3 "$HERE/scripts/qualify_gait_saved_map.py" --output "$RUN/gazebo_flat_hexapod_$run" --simulator gazebo --timeout 600 \
    --robots hexapod_ros2 > "$RUN/gazebo_flat_hexapod_$run.txt" 2>&1 9>&-
  echo "gazebo_flat_hexapod_$run exit=$? $(date -Is)" | tee -a "$RUN/progress.txt"; sleep 5
done
echo ALLDONE | tee -a "$RUN/progress.txt"
