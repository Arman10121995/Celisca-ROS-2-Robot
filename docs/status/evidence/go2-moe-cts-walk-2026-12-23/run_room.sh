#!/bin/bash
# Follow-up to run_fall.sh. The 600/800 N pushes threw the robot about 5 m to the +y side and two walks after the
# get-up ended at the arena wall (y = 6 m), so the pushes start from y = -5 here. The starts on the back are repeated
# with the policy whose gains the get-up policy shares (go2_himloco) as the control.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/go2-moe-cts-walk-20261223
LOCK="flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock"
while read -r name policy force roll y; do
  [ "$policy" = default ] && policy= || policy="legged_policy:=$policy"
  $LOCK timeout --signal=INT 600 python3 scripts/run_with_launch.py --log $W/$name.launch.log --warmup 3 --launch \
    "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=nav_empty $policy \
     legged_recovery_policy:=/workspace/molar/robot_lab_runtime/training/go2_get_up_roll_r2/policy \
     spawn_y:=$y spawn_roll:=$roll go2_perturbation_force_n:=$force go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2" \
    -- python3 scripts/screen_get_up.py --stand-height 0.32 --seconds 40 --drive 0.3 --out $W/$name.trace.json \
    > $D/results/$name.json 2> $W/$name.err < /dev/null
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done <<'CASES'
room-default-600-1 default 600 0 -5.0
room-default-800-1 default 800 0 -5.0
room-default-600-2 default 600 0 -5.0
room-default-800-2 default 800 0 -5.0
room-default-600-3 default 600 0 -5.0
room-default-800-3 default 800 0 -5.0
back-himloco-1 go2_himloco 0 3.0 -0.5
back-default-4 default 0 3.0 -0.5
back-himloco-2 go2_himloco 0 3.0 -0.5
back-default-5 default 0 3.0 -0.5
back-himloco-3 go2_himloco 0 3.0 -0.5
back-default-6 default 0 3.0 -0.5
CASES
echo "room ALLDONE" >> $D/progress.txt
