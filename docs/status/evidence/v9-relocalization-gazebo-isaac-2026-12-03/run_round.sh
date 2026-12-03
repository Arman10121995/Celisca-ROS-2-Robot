#!/bin/bash
# V9 on Gazebo and Isaac: the health monitor's relocalization (localization_relocalize:=true) under the 12-01 gyro bias
# and clean (Gazebo: EKF on its wheel controller's odometry; Isaac: odometry_source:=wheels), and the Isaac wheel strata
# (wheel-bias, wheel-dropout; health monitor only). Bumperbot nav_obstacle, goal seeds 1-3, one lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-relocalization-gazebo-isaac-20261203
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
ODOM=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01; LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do for cell in ${CELLS:-gazebo:clean gazebo:gyro-bias isaac:clean-wheels isaac:gyro-bias isaac:wheel-bias isaac:wheel-dropout}; do
  sim=${cell%%:*}; cond=${cell#*:}; out="$RUN/${sim}_${cond}_seed${seed}.json"
  case $cond in clean|clean-wheels|gyro-bias) extra=(localization_relocalize:=true);; *) extra=(localization_health:=true);; esac
  [ $sim = isaac ] && extra+=(odometry_source:=wheels)
  case $cond in clean|clean-wheels) ;; *) extra+=(sensor_faults:="$ODOM/$cond.yaml");; esac
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot nav_obstacle "$out" "${extra[@]}" > "$out.run.log" 2>&1
  echo "$sim $cond seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress.txt"
