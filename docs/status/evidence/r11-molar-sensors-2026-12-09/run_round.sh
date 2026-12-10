#!/bin/bash
# R11: MOLAR's mounted scanners from the ProBOT L technical description (front S300 at 12 cm; reverse scanner at
# 8 cm, 170 deg, /scan_rear in the costmaps). Gazebo scan probe on nav_empty (molar_hri and probot_l), then the
# CELISCA Nav2 mission (seeds 1-3) and a Bumperbot nav_obstacle mission as a regression of the shared bridge.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r11-molar-sensors-20261209; mkdir -p "$RUN" "$DIR/missions"
source "$HERE/scripts/ssd_env.sh" >/dev/null; source "$HERE/install/setup.bash"
export ROS_DOMAIN_ID=117; LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; cd "$HERE"
for robot in molar_hri probot_l; do
  [ -s "$RUN/scan-$robot.json" ] || flock -w 14400 "$LOCK" timeout --signal=INT 600 python3 scripts/run_with_launch.py \
    --log "$RUN/scan-$robot-launch.log" --warmup 45 \
    --launch "robot_model:=$robot simulator:=gazebo mode:=display map_name:=nav_empty" -- \
    python3 "$DIR/scan_probe.py" 20 > "$RUN/scan-$robot.json" 2> "$RUN/scan-$robot.err"
  echo "scan-$robot exit=$?" >> "$DIR/progress.txt"; cp "$RUN/scan-$robot.json" "$DIR/"
done
for cell in ${CELLS:-gazebo:molar_hri:celisca_floor_1_detailed:1 gazebo:molar_hri:celisca_floor_1_detailed:2 gazebo:molar_hri:celisca_floor_1_detailed:3 gazebo:bumperbot:nav_obstacle:1}; do
  IFS=: read -r sim robot map seed <<< "$cell"; name="$robot-$sim-$map-$seed"; out="$RUN/$name.json"
  [ -s "$out" ] && continue
  args="--seed $seed"; [ "$robot" = molar_hri ] && args="$args --base base_link --robot-radius 0.49"
  CHECK_ARGS="$args" flock -w 14400 "$LOCK" timeout --signal=INT 2400 \
    scripts/sim_nav_mission.sh "$sim" "$robot" "$map" "$out" > "$RUN/$name.log" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out" > "$DIR/missions/$name.json"
done
echo ALLDONE >> "$DIR/progress.txt"
