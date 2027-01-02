#!/bin/bash
# The missions of cells.txt before and after goal_step.patch; the ordinary goals only after it.
E=docs/status/evidence/v13-go2-goal-beside-block-2027-01-02; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/v13-go2-goal-beside-block-20270102; mkdir -p "$OUT/before" "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
stop() { note "$*"; exit 1; }
build() { colcon build --symlink-install --packages-select robot_lab_controller > "$OUT/build-$1.log" 2>&1 9>&- || stop "BUILD FAILED"; }
revision() {
  { git rev-parse HEAD; git status --short; git diff HEAD -- src | sha256sum
    sha256sum src/robot_lab_navigation/config/robots/unitree_{go2,a1}.yaml src/robot_lab_navigation/launch/navigation.launch.py \
      install/robot_lab_controller/lib/libgoal_latching_rpp.so; } > "$OUT/$1/revision.txt"
}
round() {
  local kind robot simulator seed ax ay bx by name
  while read -r kind robot simulator seed ax ay bx by; do
    [ "$1 $kind" = "before ordinary" ] && continue
    name=${robot}_${simulator}_nav_obstacle_seed$seed
    CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --goal-a $ax $ay --goal-b $bx $by" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /amcl_pose" \
      timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" "$robot" nav_obstacle "$OUT/$1/$name.json" \
      > "$OUT/$1/$name.txt" 2>&1 < /dev/null 9>&-
    note "$1 $name exit=$? turns $(grep -c 'Goal beside an obstacle' "$OUT/$1/$name.json.launch.log")"
  done < $E/cells.txt
}
git diff --quiet HEAD -- src/robot_lab_controller || stop "CONTROLLER SOURCES ARE NOT COMMITTED"
git apply --check $E/goal_step.patch || stop "PATCH DOES NOT APPLY"
build before; revision before; round before
git apply $E/goal_step.patch || stop "PATCH FAILED"
build after; revision after; round after
note ALLDONE
