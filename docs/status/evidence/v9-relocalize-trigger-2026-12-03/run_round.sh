#!/bin/bash
# V9: relocalization with the earlier trigger (search once the 2 s score has been below 0.8 for 1 s; accept rules
# unchanged). Bumperbot nav_obstacle, goal seeds 1-3, one lock hold per run: gyro-bias and clean on all four backends
# (EKF on wheel odometry: odometry_source:=wheels, Gazebo's wheel controller by default), phantom-near on PyBullet and MuJoCo.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-relocalize-trigger-20261203
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
SCAN=$HERE/docs/status/evidence/v9-harder-faults-2026-11-28; ODOM=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do for cell in ${CELLS:-pybullet:gyro-bias pybullet:phantom-near pybullet:clean mujoco:gyro-bias mujoco:phantom-near mujoco:clean gazebo:gyro-bias gazebo:clean isaac:gyro-bias isaac:clean}; do
  sim=${cell%%:*}; cond=${cell#*:}; out="$RUN/${sim}_${cond}_seed${seed}.json"; extra=(localization_relocalize:=true)
  case $cond in
    gyro-bias) extra+=(sensor_faults:="$ODOM/gyro-bias.yaml"); [ $sim != gazebo ] && extra+=(odometry_source:=wheels);;
    clean) [ $sim != gazebo ] && extra+=(odometry_source:=wheels);;
    phantom-near) extra+=(sensor_faults:="$SCAN/phantom-near.yaml");;
  esac
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot nav_obstacle "$out" "${extra[@]}" > "$out.run.log" 2>&1
  echo "$sim $cond seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress.txt"
