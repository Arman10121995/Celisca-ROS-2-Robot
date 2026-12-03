#!/bin/bash
# V9: the health monitor's relocalization live (localization_relocalize:=true) on PyBullet and MuJoCo:
# clean on wheel odometry, gyro-bias (EKF on wheel odometry, as in its protocol) and phantom-near,
# Bumperbot nav_obstacle, goal seeds 1-3, one lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-relocalization-20261203
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
SCAN=$HERE/docs/status/evidence/v9-harder-faults-2026-11-28; ODOM=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for sim in ${SIMS:-pybullet mujoco}; do for seed in 1 2 3; do for cond in ${CONDITIONS:-gyro-bias phantom-near clean-wheels}; do
  out="$RUN/${sim}_${cond}_seed${seed}.json"
  case $cond in
    clean-wheels) extra=(localization_relocalize:=true odometry_source:=wheels);;
    phantom-near) extra=(localization_relocalize:=true sensor_faults:="$SCAN/$cond.yaml");;
    gyro-bias) extra=(localization_relocalize:=true odometry_source:=wheels sensor_faults:="$ODOM/$cond.yaml");;
  esac
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1500 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot nav_obstacle "$out" "${extra[@]}" > "$out.run.log" 2>&1
  echo "$sim $cond seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done; done
echo "ALLDONE" >> "$DIR/progress.txt"
