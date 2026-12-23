#!/bin/bash
# The default walk survives 200 and 400 N, so harder pushes and a start on the back to test its hand-over to the
# get-up policy, whose gains differ.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/go2-moe-cts-walk-20261223
LOCK="flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock"
while read -r name policy force roll; do
  [ "$policy" = default ] && policy= || policy="legged_policy:=$policy"
  $LOCK timeout --signal=INT 600 python3 scripts/run_with_launch.py --log $W/$name.launch.log --warmup 3 --launch \
    "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=nav_empty $policy \
     legged_recovery_policy:=/workspace/molar/robot_lab_runtime/training/go2_get_up_roll_r2/policy \
     spawn_roll:=$roll go2_perturbation_force_n:=$force go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2" \
    -- python3 scripts/screen_get_up.py --stand-height 0.32 --seconds 40 --drive 0.3 --out $W/$name.trace.json \
    > $D/results/$name.json 2> $W/$name.err < /dev/null
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done <<'CASES'
fall-default-600-1 default 600 0
fall-default-800-1 default 800 0
fall-default-back-1 default 0 3.0
fall-default-600-2 default 600 0
fall-default-800-2 default 800 0
fall-default-back-2 default 0 3.0
fall-default-600-3 default 600 0
fall-default-800-3 default 800 0
fall-default-back-3 default 0 3.0
CASES
echo "fall ALLDONE" >> $D/progress.txt
