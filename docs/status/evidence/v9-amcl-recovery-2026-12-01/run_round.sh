#!/bin/bash
# V9: the 12-01 odometry/IMU protocol with AMCL's random-particle recovery on (amcl_recovery:=true):
# clean and the 0.1 rad/s gyro bias, goal seeds 1-3, one lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-amcl-recovery-20261201
DIR=$(cd "$(dirname "$0")" && pwd); FAULTS=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01
mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do for cond in ${CONDITIONS:-clean gyro-bias}; do
  out="$RUN/${cond}_seed${seed}.json"; extra=(odometry_source:=wheels amcl_recovery:=true)
  [ $cond != clean ] && extra+=(sensor_faults:="$FAULTS/$cond.yaml")
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 1800 "$LOCK" timeout --signal=INT 1500 \
    "$HERE/scripts/sim_nav_mission.sh" mujoco bumperbot nav_obstacle "$out" "${extra[@]}" > "$out.run.log" 2>&1
  echo "$cond seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done
echo "ALLDONE ${CONDITIONS:-}" >> "$DIR/progress.txt"
