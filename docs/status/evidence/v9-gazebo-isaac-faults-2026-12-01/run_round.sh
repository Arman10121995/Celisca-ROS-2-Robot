#!/bin/bash
# V9 on Gazebo and Isaac: the 11-28 scan strata (clean, phantom-near, scan-delay, near-outliers) on Bumperbot nav_obstacle,
# goal seeds 1-3, localization health monitor recording, one lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-gazebo-isaac-faults-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
SCAN=$HERE/docs/status/evidence/v9-harder-faults-2026-11-28
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for sim in ${SIMS:-gazebo isaac}; do for seed in 1 2 3; do for cond in ${CONDITIONS:-clean phantom-near scan-delay near-outliers}; do
  out="$RUN/${sim}_${cond}_seed${seed}.json"; extra=(localization_health:=true)
  [ $cond != clean ] && extra+=(sensor_faults:="$SCAN/$cond.yaml")
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot nav_obstacle "$out" "${extra[@]}" > "$out.run.log" 2>&1
  echo "$sim $cond seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done; done
echo ALLDONE >> "$DIR/progress.txt"
