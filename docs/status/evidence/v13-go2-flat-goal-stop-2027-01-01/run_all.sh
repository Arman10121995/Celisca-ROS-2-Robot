#!/bin/bash
# Go2 flat missions at fixed goals (cells.txt) before and after goal_stop.patch.
E=docs/status/evidence/v13-go2-flat-goal-stop-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/v13-go2-flat-goal-stop-20270101; mkdir -p "$OUT/before" "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
revision() {
  { git rev-parse HEAD; git status --short; git diff HEAD -- src | sha256sum
    sha256sum src/robot_lab_navigation/config/robots/unitree_go2.yaml src/robot_lab_navigation/launch/navigation.launch.py \
      install/robot_lab_controller/lib/libclosest_approach_goal_checker.so; } > "$OUT/$1/revision.txt"
}
round() {
  local simulator seed ax ay bx by name
  while read -r simulator seed ax ay bx by; do
    name=unitree_go2_${simulator}_nav_obstacle_seed$seed
    CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --goal-a $ax $ay --goal-b $bx $by" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /amcl_pose" \
      timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" unitree_go2 nav_obstacle "$OUT/$1/$name.json" \
      > "$OUT/$1/$name.txt" 2>&1 < /dev/null 9>&-
    note "$1 $name exit=$? closest-approach stops $(grep -c 'Goal reached: stopping' "$OUT/$1/$name.json.launch.log")"
  done < $E/cells.txt
}
revision before; round before
git apply $E/goal_stop.patch || { note "PATCH FAILED"; exit 1; }
colcon build --symlink-install --packages-select robot_lab_controller > "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
revision after; round after
note ALLDONE
