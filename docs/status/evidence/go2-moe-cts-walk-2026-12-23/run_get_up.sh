#!/bin/bash
# The get-up hand-over after a push: three rounds with the default walk (its gains differ from the get-up policy's),
# then go2_himloco (same gains). Naming the get-up policy selects the default walk.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/go2-moe-cts-walk-20261223
LOCK="flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock"
while read -r name policy force; do
  [ "$policy" = default ] && policy= || policy="legged_policy:=$policy"
  $LOCK timeout --signal=INT 600 python3 scripts/run_with_launch.py --log $W/$name.launch.log --warmup 3 --launch \
    "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=nav_empty $policy \
     legged_recovery_policy:=/workspace/molar/robot_lab_runtime/training/go2_get_up_roll_r2/policy \
     go2_perturbation_force_n:=$force go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2" \
    -- python3 scripts/screen_get_up.py --stand-height 0.32 --seconds 40 --drive 0.3 --out $W/$name.trace.json \
    > $D/results/$name.json 2> $W/$name.err < /dev/null
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done <<'CASES'
switch-default-200-1 default 200
switch-default-400-1 default 400
switch-default-200-2 default 200
switch-default-400-2 default 400
switch-default-200-3 default 200
switch-default-400-3 default 400
switch-himloco-200-1 go2_himloco 200
switch-himloco-400-1 go2_himloco 400
CASES
echo "get-up ALLDONE" >> $D/progress.txt
