#!/bin/bash
# Hill missions with and without the footprint layer (terrain_footprint_clearing), in turn at the same goals.
# Same mission and checks as v4-terrain-nav-moe-2026-12-25/run_round.sh; also records the path and the local costmap.
cd /workspace/molar/ros_ws/bumperbot_ws || exit 1
E=docs/status/evidence/v4-footprint-clearing-2026-12-27
OUT=${OUT:-/workspace/molar/robot_lab_runtime/v4-footprint-clearing-20261227}; REPEATS=${REPEATS:-3}
mkdir -p "$OUT/off" "$OUT/on"
export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash
{ git rev-parse HEAD; sha256sum src/robot_lab_navigation/launch/navigation.launch.py src/robot_lab_bringup/launch/simulated_robot.launch.py; } > "$OUT/revision.txt"
for run in $(seq "$REPEATS"); do
  while read -r sim robot map seed ax ay bx by kind; do
    base=base; body=
    case $robot in unitree_g1_29dof) base=pelvis;; unitree_b2) body="--body 1.10 0.50";; esac
    for set in off on; do
      value=false; [ $set = on ] && value=true
      name=${robot}_${sim}_${map}_seed${seed}_run$run
      CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $seed $body --goal-a $ax $ay --goal-b $bx $by" \
      EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose /plan /local_costmap/costmap /local_costmap/published_footprint" \
        timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$sim" "$robot" "$map" "$OUT/$set/$name.json" \
        terrain_footprint_clearing:=$value > "$OUT/$set/$name.txt" 2>&1 9>&- < /dev/null
      echo "$set $name $kind exit=$? $(date -Is)" >> "$OUT/progress.txt"
    done
  done < <(/usr/bin/grep -v '^#' $E/cells.txt)
done
echo ALLDONE >> "$OUT/progress.txt"
