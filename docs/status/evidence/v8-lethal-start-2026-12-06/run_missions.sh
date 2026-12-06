#!/bin/bash
# V8 after the behaviour-tree change: the full CELISCA Nav2 mission (the 11-22 protocol, seeds 1-3)
# and, as a regression check of the shared spin tree, Bumperbot's nav_obstacle mission.
#   CELLS "<sim>:<robot>:<map>:<seed> ..."
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v8-lethal-start-20261206/missions; mkdir -p "$RUN" "$DIR/missions"
source "$HERE/scripts/ssd_env.sh" >/dev/null
export ROS_DOMAIN_ID=117; LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; cd "$HERE"
for cell in ${CELLS:-gazebo:molar_hri:celisca_floor_1_detailed:1 gazebo:molar_hri:celisca_floor_1_detailed:2 gazebo:molar_hri:celisca_floor_1_detailed:3 gazebo:bumperbot:nav_obstacle:1 mujoco:bumperbot:nav_obstacle:1}; do
  IFS=: read -r sim robot map seed <<< "$cell"; name="$robot-$sim-$map-$seed"; out="$RUN/$name.json"
  [ -s "$out" ] && continue
  args="--seed $seed"; [ "$robot" = molar_hri ] && args="$args --base base_link --robot-radius 0.49"
  CHECK_ARGS="$args" flock -w 3600 "$LOCK" timeout --signal=INT 2400 \
    scripts/sim_nav_mission.sh "$sim" "$robot" "$map" "$out" > "$RUN/$name.log" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-missions.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out" > "$DIR/missions/$name.json"
  grep -h "lethal\|Running \|Exiting\|failed\|Goal \|Reached the goal" "$out.launch.log" \
    | grep -v "Creating\|Configuring\|Activating\|Dbg\|MESA\|libEGL\|rcl" \
    | sed 's/\[[0-9.]*\]//' | cut -c1-200 > "$DIR/missions/$name.events.txt"
done
echo "missions ALLDONE" >> "$DIR/progress-missions.txt"
