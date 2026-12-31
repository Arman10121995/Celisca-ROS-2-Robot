#!/bin/bash
# R10.6: the walks that failed in run_terrain.sh, at turn rates the gait can execute (turn_limit.py), and with
# the feet seated before Arm. Pass marks as in terrain_probe.py. Usage: run_turns.sh [simulator ...]
HERE=/workspace/molar/ros_ws/bumperbot_ws; E=$(dirname "$(realpath "$0")")
RUN=${OUT:-/workspace/molar/robot_lab_runtime/r106-gait-terrain-20261231}; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git -C "$HERE" rev-parse HEAD; git -C "$HERE" status --short; } > "$RUN/revision.txt"
walk() { local simulator=$1 robot=$2 world=$3 speed=$4 yaw=$5 name=${1}_${2}_$3
  # 9>&-: a leftover process must not keep the lock.
  GAIT_SPEED=$speed GAIT_YAW=$yaw GAIT_SEAT=1 GAIT_WALL_BUDGET=900 timeout --signal=INT --kill-after=60 1000 \
    python3 "$E/terrain_probe.py" "$robot" "$simulator" "$world" "$RUN/$name" > "$RUN/$name.txt" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" | tee -a "$RUN/progress.txt"; sleep 5
}
for simulator in ${*:-mujoco pybullet gazebo isaac}; do
  walk "$simulator" hexapod_ros2 gait_low_relief .024 .05
  walk "$simulator" lab_centipede gait_low_relief .033 .035
  walk "$simulator" lab_centipede gait_rough_relief .033 .035
  [ "$simulator" = pybullet ] && walk "$simulator" lab_octopod gait_rough_relief .045 .12
done
echo ALLDONE | tee -a "$RUN/progress.txt"
