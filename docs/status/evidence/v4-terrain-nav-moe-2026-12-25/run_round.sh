#!/bin/bash
# V4 terrain nav repeated with the Go2's current default walk policy: same mission, map, seeds and checks as 2026-12-18.
# usage: [MORE_TOPICS="/joint_states /imu/out"] [BODY="1.10 0.50"] [GOALS="--goal-a X Y --goal-b X Y"] [LAUNCH_ARGS="spin_in_place:=false"] OUT=<ssd dir> CELLS="sim:robot:map:seed ..." run_round.sh
cd "$(dirname "$0")/../../../.." || exit 1
OUT=${OUT:-/workspace/molar/robot_lab_runtime/v4-terrain-nav-moe-20261225/round1}; mkdir -p "$OUT"
export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash
git rev-parse HEAD > "$OUT/revision.txt"
for c in $CELLS; do
  IFS=: read -r sim robot map seed <<< "$c"
  name=${robot}_${sim}_${map}_seed${seed}
  base=base; [ "$robot" = unitree_g1_29dof ] && base=pelvis   # the G1 description is rooted at pelvis
  CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $seed${BODY:+ --body $BODY}${GOALS:+ $GOALS}" \
  EXTRA_BAG_TOPICS="/scan /scan_raw /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose $MORE_TOPICS" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$sim" "$robot" "$map" "$OUT/$name.json" $LAUNCH_ARGS > "$OUT/$name.txt" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" >> "$OUT/progress.txt"
done
echo ALLDONE >> "$OUT/progress.txt"
