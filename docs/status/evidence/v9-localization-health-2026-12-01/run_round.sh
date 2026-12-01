#!/bin/bash
# V9: the localization health monitor live (localization_health:=true) on PyBullet: clean, phantom-near and gyro-bias
# (EKF on wheel odometry for gyro-bias, as in its protocol), goal seeds 1-3, one lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-localization-health-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
SCAN=$HERE/docs/status/evidence/v9-harder-faults-2026-11-28; ODOM=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do for cond in ${CONDITIONS:-clean phantom-near gyro-bias}; do
  out="$RUN/${cond}_seed${seed}.json"
  case $cond in
    clean) extra=(localization_health:=true);;
    phantom-near) extra=(localization_health:=true sensor_faults:="$SCAN/$cond.yaml");;
    gyro-bias) extra=(localization_health:=true odometry_source:=wheels sensor_faults:="$ODOM/$cond.yaml");;
  esac
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 1800 "$LOCK" timeout --signal=INT 1500 \
    "$HERE/scripts/sim_nav_mission.sh" pybullet bumperbot nav_obstacle "$out" "${extra[@]}" > "$out.run.log" 2>&1
  echo "$cond seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done
echo "ALLDONE ${CONDITIONS:-}" >> "$DIR/progress.txt"
