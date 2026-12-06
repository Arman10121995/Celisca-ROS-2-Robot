#!/bin/bash
# V9: health-monitor relocalization (localization_relocalize:=true, the 12-03 trigger) on two more maps: nav_maze
# (repetitive corridors, where a wrong but similar place could fit) and small_house (furnished rooms).
# Bumperbot's mission, seeds 1-3, MuJoCo and PyBullet, EKF on wheel odometry as on 12-03:
#   gyro-reloc  the 12-01 gyro bias (0.1 rad/s, 20-60 s) with relocalization
#   gyro-off    the same fault without it
#   clean-reloc no fault, with relocalization (false corrections)
# VARIANT=carried: after the odometry carry-forward and turn guard; reports go to carried/.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-relocalize-maps-20261206${VARIANT:+-$VARIANT}
DIR=$(cd "$(dirname "$0")" && pwd)${VARIANT:+/$VARIANT}; mkdir -p "$RUN" "$DIR"; export ROS_DOMAIN_ID=117
ODOM=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in ${SEEDS:-1 2 3}; do for map in ${MAPS:-nav_maze small_house}; do for sim in ${SIMS:-mujoco pybullet}; do
  for cond in ${CONDS:-gyro-reloc gyro-off clean-reloc}; do
    out="$RUN/${sim}_${map}_${cond}_seed${seed}.json"; extra=(odometry_source:=wheels)
    case $cond in
      gyro-reloc) extra+=(sensor_faults:="$ODOM/gyro-bias.yaml" localization_relocalize:=true);;
      gyro-off) extra+=(sensor_faults:="$ODOM/gyro-bias.yaml");;
      clean-reloc) extra+=(localization_relocalize:=true);;
    esac
    [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
      "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot $map "$out" "${extra[@]}" > "$out.run.log" 2>&1
    echo "$sim $map $cond seed$seed exit=$?" >> "$DIR/progress.txt"
    sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out" > "$DIR/$(basename "$out")"
    sleep 3
  done
done; done; done
echo ALLDONE >> "$DIR/progress.txt"
