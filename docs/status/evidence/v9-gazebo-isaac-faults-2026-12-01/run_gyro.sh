#!/bin/bash
# V9: the 12-01 gyro-bias stratum on Gazebo (EKF on its wheel controller's odometry by default) and Isaac
# (odometry_source:=wheels, with a clean wheel-odometry baseline); goal seeds 1-3, health monitor recording.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-gazebo-isaac-faults-20261201
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
ODOM=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01; LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do for cell in gazebo:gyro-bias isaac:clean-wheels isaac:gyro-bias; do
  sim=${cell%%:*}; cond=${cell#*:}; out="$RUN/${sim}_${cond}_seed${seed}.json"; extra=(localization_health:=true)
  [ $sim = isaac ] && extra+=(odometry_source:=wheels)
  [ $cond = gyro-bias ] && extra+=(sensor_faults:="$ODOM/gyro-bias.yaml")
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot nav_obstacle "$out" "${extra[@]}" > "$out.run.log" 2>&1
  echo "$sim $cond seed$seed exit=$?" >> "$DIR/progress-gyro.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress-gyro.txt"
