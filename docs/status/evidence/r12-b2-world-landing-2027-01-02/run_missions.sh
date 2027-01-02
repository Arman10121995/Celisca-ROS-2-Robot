#!/bin/bash
# The deployed and the r7 walking policy of the B2 at the same goals (those fixed for r6), in turn. Starts only if judge.py allows it.
E=docs/status/evidence/r12-b2-world-landing-2027-01-02; cd /workspace/molar/ros_ws/bumperbot_ws
POLICY=/workspace/molar/robot_lab_runtime/training/b2_slopes_r7/policy
OUT=/workspace/molar/robot_lab_runtime/r12-b2-r7-missions-20270102; mkdir -p "$OUT/deployed" "$OUT/r7"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
python3 $E/judge.py > "$OUT/judge.txt" 2>&1 || { note "r7 MAY NOT DRIVE"; cat "$OUT/judge.txt"; exit 1; }
FILES="src/robot_lab_navigation/launch/navigation.launch.py src/robot_lab_navigation/config/robots/unitree_b2.yaml src/robot_lab_robots/config/robots.yaml"
git diff --quiet HEAD -- $FILES || { note "B2 SETTINGS ARE NOT COMMITTED"; exit 1; }
{ git rev-parse HEAD; git status --short; sha256sum "$POLICY/policy.onnx" $FILES; } > "$OUT/revision.txt"
while read -r simulator map seed ax ay bx by; do
  for set in deployed r7; do
    name=unitree_b2_${simulator}_${map}_seed$seed; args=()
    [ $set = r7 ] && args=("legged_policy:=$POLICY")
    CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --body 1.10 0.50 --goal-a $ax $ay --goal-b $bx $by" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
      timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" unitree_b2 "$map" "$OUT/$set/$name.json" "${args[@]}" \
      > "$OUT/$set/$name.txt" 2>&1 < /dev/null 9>&-
    note "$set $name exit=$?"
  done
done < docs/status/evidence/r12-b2-r6-missions-2027-01-02/cells.txt
note ALLDONE
