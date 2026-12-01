#!/bin/bash
# V9 on PyBullet: the 11-28 scan strata (EKF on the default odometry) and the 12-01 odometry/IMU strata
# (odometry_source:=wheels), each with its own clean baseline; Bumperbot nav_obstacle, goal seeds 1-3, one lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-pybullet-faults-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
SCAN=$HERE/docs/status/evidence/v9-harder-faults-2026-11-28; ODOM=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do for cond in ${CONDITIONS:-clean phantom-near scan-delay near-outliers clean-wheels gyro-bias wheel-bias wheel-dropout}; do
  out="$RUN/${cond}_seed${seed}.json"
  case $cond in
    clean) extra=();;
    clean-wheels) extra=(odometry_source:=wheels);;
    phantom-near|scan-delay|near-outliers) extra=(sensor_faults:="$SCAN/$cond.yaml");;
    *) extra=(odometry_source:=wheels sensor_faults:="$ODOM/$cond.yaml");;
  esac
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 1800 "$LOCK" timeout --signal=INT 1500 \
    "$HERE/scripts/sim_nav_mission.sh" pybullet bumperbot nav_obstacle "$out" "${extra[@]}" > "$out.run.log" 2>&1
  echo "$cond seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done
echo "ALLDONE ${CONDITIONS:-}" >> "$DIR/progress.txt"
