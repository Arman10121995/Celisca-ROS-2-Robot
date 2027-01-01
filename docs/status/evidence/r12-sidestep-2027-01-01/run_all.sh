#!/bin/bash
# The hill missions of the Go2 and the A1 with the sidestep at the goal (sidestep.patch sets it per robot), 37 missions.
# Compared with the latest recorded run of the same goals with the same checker and terrain friction (README).
E=docs/status/evidence/r12-sidestep-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-sidestep-20270101; mkdir -p "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
FEET=/workspace/molar/robot_lab_runtime/r12-heightfield-feet-20270101
/usr/bin/grep -q ALLDONE "$FEET/progress.txt" || { note "HEIGHTFIELD ROUND IS NOT COMPLETE"; exit 1; }
colcon build --symlink-install --packages-select robot_lab_controller --cmake-args -DBUILD_TESTING=ON > "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
ctest --test-dir build/robot_lab_controller -R "sidestep|closest_approach|goal_latch|goal_poses" --output-on-failure > "$OUT/ctest.txt" 2>&1 9>&- \
  || { note "TESTS FAILED"; exit 1; }
source install/setup.bash
git apply $E/sidestep.patch || { note "PATCH FAILED"; exit 1; }
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_navigation/launch/navigation.launch.py src/robot_lab_navigation/config/robots/unitree_{go2,a1}.yaml; } > "$OUT/after/revision.txt"
while read -r simulator robot map seed ax ay bx by; do
  name=${robot}_${simulator}_${map}_seed$seed
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --goal-a $ax $ay --goal-b $bx $by" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" "$robot" "$map" "$OUT/after/$name.json" \
    > "$OUT/after/$name.txt" 2>&1 < /dev/null 9>&-
  note "after $name exit=$?"
done < $E/cells.txt
# The setting waits for the verdict, so the rounds behind this one run without it.
git apply -R $E/sidestep.patch || note "PATCH NOT REMOVED"
note ALLDONE
