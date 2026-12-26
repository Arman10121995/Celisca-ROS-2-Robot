#!/bin/bash
# The deployed and the trained hill policy on the same goals, in turn: Nav2 missions on generated hills, one flat
# mission and the stop test. Same mission, checks and settings as v4-terrain-nav-moe-2026-12-25/run_round.sh.
# run_hill_missions.sh b2|go2|a1 [trained policy folder]
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
robot=$1; policy=${2:-/workspace/molar/robot_lab_runtime/training/${robot}_slopes_r1/policy}
[ -f "$policy/policy.onnx" ] || { echo "no policy in $policy"; exit 1; }
OUT=${OUT:-/workspace/molar/robot_lab_runtime/r12-hill-missions-20261226/$robot}; mkdir -p "$OUT/deployed" "$OUT/trained"
export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash
{ git rev-parse HEAD; sha256sum "$policy/policy.onnx"; } > "$OUT/revision.txt"
case $robot in b2) body="--body 1.10 0.50"; flat="mujoco isaac";; go2) body=; flat="mujoco gazebo";; a1) body=; flat="mujoco isaac";; esac
mission() { # sim map seed set [goals]
  local name=unitree_${robot}_$1_$2_seed$3 args=
  [ "$4" = trained ] && args="legged_policy:=$policy"
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $3 $body $5" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$1" "unitree_$robot" "$2" "$OUT/$4/$name.json" $args \
    > "$OUT/$4/$name.txt" 2>&1 9>&-
  echo "$4 $name exit=$? $(date -Is)" >> "$OUT/progress.txt"
}
while read -r sim map seed ax ay bx by; do
  for set in deployed trained; do mission "$sim" "$map" "$seed" $set "--goal-a $ax $ay --goal-b $bx $by" < /dev/null; done
done < <(python3 $E/hill_cells.py "$robot")
for sim in $flat; do
  for set in deployed trained; do
    mission "$sim" nav_obstacle 1 $set
    args=(); [ $set = trained ] && args=(--launch-arg "legged_policy:=$policy")
    timeout --signal=INT --kill-after=60 1200 python3 docs/status/evidence/v4-terrain-nav-moe-2026-12-25/stop_screen.py \
      --robot "unitree_$robot" --simulator "$sim" --map generated_hills_legged --output "$OUT/$set/stop_$sim" "${args[@]}" \
      > "$OUT/$set/stop_$sim.txt" 2>&1 9>&-
    echo "$set stop $sim exit=$? $(date -Is)" >> "$OUT/progress.txt"
  done
done
echo ALLDONE >> "$OUT/progress.txt"
