#!/bin/bash
# The B2 at the goals of cells.txt with its recorded speeds (before) and with 0.6 m/s (after, speed.patch), in turn.
E=docs/status/evidence/r12-b2-walking-speed-2027-01-02; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-b2-walking-speed-20270102; mkdir -p "$OUT/before" "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
stop() { note "$1"; note STOPPED; exit 1; }
CONFIG=src/robot_lab_navigation/config/robots/unitree_b2.yaml
git diff --quiet HEAD -- $CONFIG src/robot_lab_robots/config/robots.yaml || stop "B2 SETTINGS ARE NOT COMMITTED"
git apply --check $E/speed.patch || stop "PATCH DOES NOT APPLY"
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_navigation/launch/navigation.launch.py $CONFIG src/robot_lab_robots/config/robots.yaml; } > "$OUT/revision.txt"
while read -r simulator map seed ax ay bx by; do
  for set in before after; do
    if [ $set = after ]; then git apply $E/speed.patch || stop "PATCH FAILED"; fi
    name=unitree_b2_${simulator}_${map}_seed$seed
    CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --body 1.10 0.50 --goal-a $ax $ay --goal-b $bx $by" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
      timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" unitree_b2 "$map" "$OUT/$set/$name.json" \
      > "$OUT/$set/$name.txt" 2>&1 < /dev/null 9>&-
    note "$set $name exit=$?"
    if [ $set = after ]; then git apply -R $E/speed.patch || stop "PATCH NOT REMOVED"; fi
  done
done < $E/cells.txt
note ALLDONE
