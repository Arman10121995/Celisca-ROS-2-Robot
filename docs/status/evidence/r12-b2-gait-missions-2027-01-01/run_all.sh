#!/bin/bash
# The deployed and the r4 walking policy of the B2 at the same goals (cells.txt), in turn. Starts only if judge.py allows it.
E=docs/status/evidence/r12-b2-gait-missions-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
POLICY=/workspace/molar/robot_lab_runtime/training/b2_slopes_r4/policy
OUT=/workspace/molar/robot_lab_runtime/r12-b2-gait-missions-20270101; mkdir -p "$OUT/deployed" "$OUT/r4"
python3 $E/judge.py docs/status/evidence/r12-heightfield-feet-2027-01-01/rejudge/b2_r4_rules > "$OUT/judge.txt" || { echo "r4 may not drive"; cat "$OUT/judge.txt"; exit 1; }
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; git status --short; sha256sum "$POLICY/policy.onnx"; } > "$OUT/revision.txt"
while read -r simulator map seed ax ay bx by; do
  for set in deployed r4; do
    name=unitree_b2_${simulator}_${map}_seed$seed; args=()
    [ $set = r4 ] && args=("legged_policy:=$POLICY")
    CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --body 1.10 0.50 --goal-a $ax $ay --goal-b $bx $by" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
      timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" unitree_b2 "$map" "$OUT/$set/$name.json" "${args[@]}" \
      > "$OUT/$set/$name.txt" 2>&1 < /dev/null 9>&-
    echo "$set $name exit=$? $(date -Is)" >> "$OUT/progress.txt"
  done
done < $E/cells.txt
echo ALLDONE >> "$OUT/progress.txt"
