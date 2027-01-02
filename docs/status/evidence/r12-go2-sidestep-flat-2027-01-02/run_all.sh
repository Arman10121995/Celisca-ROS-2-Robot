#!/bin/bash
# The Go2 at the goals of cells.txt with its committed settings (sidestep on).
E=docs/status/evidence/r12-go2-sidestep-flat-2027-01-02; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-go2-sidestep-flat-20270102; mkdir -p "$OUT/reports"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
CONFIG=src/robot_lab_navigation/config/robots/unitree_go2.yaml
git diff --quiet HEAD -- $CONFIG src/robot_lab_navigation/launch src/robot_lab_robots/config/robots.yaml || { note STOPPED, SETTINGS ARE NOT COMMITTED; exit 1; }
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_navigation/launch/navigation.launch.py $CONFIG src/robot_lab_robots/config/robots.yaml; } > "$OUT/revision.txt"
while read -r simulator map seed ax ay bx by; do
  name=unitree_go2_${simulator}_${map}_seed$seed
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --goal-a $ax $ay --goal-b $bx $by" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose /plan" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" unitree_go2 "$map" "$OUT/reports/$name.json" \
    > "$OUT/reports/$name.txt" 2>&1 < /dev/null 9>&-
  note "$name exit=$?"
done < $E/cells.txt
note ALLDONE
