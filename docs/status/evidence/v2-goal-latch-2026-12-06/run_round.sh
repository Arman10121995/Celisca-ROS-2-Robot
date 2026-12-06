#!/bin/bash
# V2: Regulated Pure Pursuit with the goal latch (robot_lab_controller::GoalLatchingRPP, rpp_goal_latch:=true,
# the default). Bumperbot's mission (detour, cancel, resume, near-obstacle goal; 0.30 m / 15 deg by truth).
#   CELLS    "<sim>:<map>:<seed>[:<robot>] ..."  (robot default bumperbot; nav_dynamic runs get
#            actor_collisions:=true, as on 12-06; molar_hri and unitree_a1 use their earlier rounds' checks)
#   VARIANT  output folder;  EXTRA_ARGS  more launch arguments (e.g. rpp_goal_latch:=false)
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
VARIANT=${VARIANT:-latch}; RUN=/workspace/molar/robot_lab_runtime/v2-goal-latch-20261206/$VARIANT
mkdir -p "$RUN" "$DIR/$VARIANT"
source "$HERE/scripts/ssd_env.sh" >/dev/null
export ROS_DOMAIN_ID=117; LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; cd "$HERE"
for cell in ${CELLS:-isaac:nav_dynamic:3 isaac:nav_dynamic:3b isaac:nav_dynamic:3c}; do
  IFS=: read -r sim map run robot <<< "$cell"; robot=${robot:-bumperbot}; seed=${run%%[a-z]*}
  name="$sim-$map-$run"; [ "$robot" = bumperbot ] || name="$robot-$name"; out="$RUN/$name.json"
  [ -s "$out" ] && continue
  extra=(); [ "$map" = nav_dynamic ] && extra=(actor_collisions:=true)
  args="--seed $seed"
  [ "$robot" = molar_hri ] && args="$args --base base_link --robot-radius 0.49"
  [ "$robot" = unitree_a1 ] && args="$args --base base --max-yaw-error-deg 0"
  CHECK_ARGS="$args" flock -w 3600 "$LOCK" timeout --signal=INT 2400 \
    scripts/sim_nav_mission.sh "$sim" "$robot" "$map" "$out" "${extra[@]}" ${EXTRA_ARGS:-} > "$RUN/$name.log" 2>&1
  echo "$VARIANT $name exit=$?" >> "$DIR/progress-$VARIANT.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out" > "$DIR/$VARIANT/$name.json"
  grep -h "Goal position\|progress\|lethal\|Running \|Exiting\|Goal \|Reached the goal\|GoalLatchingRPP\|Failed to" "$out.launch.log" \
    | grep -v "Creating\|Configuring\|Activating\|Deactivating\|Cleaning\|Dbg\|MESA\|libEGL\|rcl\|progress_checker" \
    | sed 's/\[[0-9.]*\]//' | cut -c1-200 > "$DIR/$VARIANT/$name.events.txt"
  sleep 3
done
echo "$VARIANT ALLDONE" >> "$DIR/progress-$VARIANT.txt"
