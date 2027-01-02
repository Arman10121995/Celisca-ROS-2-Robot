#!/bin/bash
# The A1 at the goals of cells.txt with its recorded route clearance (before) and the Go2's (after, clearance.patch).
E=docs/status/evidence/r12-a1-route-clearance-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-a1-route-clearance-20270101; mkdir -p "$OUT/before" "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
stop() { note "$1"; note STOPPED; exit 1; }
CONFIG=src/robot_lab_navigation/config/robots/unitree_a1.yaml
# The A1 policy round was stopped early by hand; its verdict is checked below.
for round in r12-sidestep-20270101 r12-other-clocks-20270101; do
  /usr/bin/grep -q ALLDONE /workspace/molar/robot_lab_runtime/$round/progress.txt || stop "$round IS NOT COMPLETE"
done
for round in r12-a1-hill-missions r12-sidestep; do
  /usr/bin/grep -q "^Pending" docs/status/evidence/$round-2027-01-01/README.md && stop "$round HAS NO VERDICT"
done
git diff --quiet HEAD -- $CONFIG src/robot_lab_robots/config/robots.yaml || stop "A1 SETTINGS ARE NOT COMMITTED"
git apply --check $E/clearance.patch || stop "PATCH DOES NOT APPLY"
for set in before after; do
  [ $set = after ] && git apply $E/clearance.patch
  { git rev-parse HEAD; git status --short; sha256sum src/robot_lab_navigation/launch/navigation.launch.py $CONFIG src/robot_lab_robots/config/robots.yaml; } > "$OUT/$set/revision.txt"
  while read -r simulator map seed ax ay bx by; do
    name=unitree_a1_${simulator}_${map}_seed$seed
    CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --goal-a $ax $ay --goal-b $bx $by" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose /plan" \
      timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" unitree_a1 "$map" "$OUT/$set/$name.json" \
      > "$OUT/$set/$name.txt" 2>&1 < /dev/null 9>&-
    note "$set $name exit=$?"
  done < $E/cells.txt
done
# The setting waits for the verdict.
git apply -R $E/clearance.patch || note "PATCH NOT REMOVED"
note ALLDONE
