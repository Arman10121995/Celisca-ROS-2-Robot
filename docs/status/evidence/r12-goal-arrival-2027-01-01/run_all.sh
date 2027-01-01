#!/bin/bash
# 41 missions of the robots that plan forward arcs, at fixed goals: stopping at the tolerance's edge, then at the
# closest approach (closest_approach.patch). Both halves run the same build; only the launch file changes.
E=docs/status/evidence/r12-goal-arrival-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-goal-arrival-20270101; mkdir -p "$OUT/before" "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
LAUNCH=src/robot_lab_navigation/launch/navigation.launch.py
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
revision() { { git rev-parse HEAD; git status --short; sha256sum $LAUNCH; } > "$OUT/$1/revision.txt"; }
mission() { # set simulator robot map seed goals
  local name=$3_$2_$4_seed$5 body=
  [ "$3" = unitree_b2 ] && body="--body 1.10 0.50"
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $5 $body --goal-a $6 $7 --goal-b $8 $9" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$2" "$3" "$4" "$OUT/$1/$name.json" \
    > "$OUT/$1/$name.txt" 2>&1 < /dev/null 9>&-
  note "$1 $name exit=$?"
}
round() {
  local simulator robot map seed ax ay bx by
  while read -r simulator robot map seed ax ay bx by; do
    mission "$1" "$simulator" "$robot" "$map" "$seed" "$ax" "$ay" "$bx" "$by"
  done < $E/cells.txt
}
colcon build --symlink-install --packages-select robot_lab_controller --cmake-args -DBUILD_TESTING=ON > "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
ctest --test-dir build/robot_lab_controller -R "closest_approach|goal_latch|goal_poses" --output-on-failure > "$OUT/ctest.txt" 2>&1 9>&- \
  || { note "TESTS FAILED"; exit 1; }
source install/setup.bash
revision before; round before
git apply $E/closest_approach.patch || { note "PATCH FAILED"; exit 1; }
revision after; round after
note "closest approach stops $(cat "$OUT"/after/*.launch.log | grep -c 'Goal reached: stopping') (before: $(cat "$OUT"/before/*.launch.log | grep -c 'Goal reached: stopping'))"
note ALLDONE
