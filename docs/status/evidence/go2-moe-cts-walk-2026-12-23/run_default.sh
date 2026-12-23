#!/bin/bash
# The new default from plain launches that name no policy: one Nav2 mission per simulator, then the get-up hand-over
# after a push, with the default (whose gains differ from the get-up policy's) and with go2_himloco (same gains).
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/go2-moe-cts-walk-20261223; mkdir -p $W
LOCK="flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock"
for sim in isaac mujoco gazebo; do
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed 1" $LOCK timeout --signal=INT 1800 \
    scripts/sim_nav_mission.sh $sim unitree_go2 nav_obstacle $D/results/default-$sim-1.json > $W/default-$sim-1.run.log 2>&1
  echo "default $sim seed=1 exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
# case, walk policy argument (empty: the default), push in N
while read -r name policy force; do
  [ "$policy" = default ] && policy= || policy="legged_policy:=$policy"
  $LOCK timeout --signal=INT 600 python3 scripts/run_with_launch.py --log $W/$name.launch.log --warmup 3 --launch \
    "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=nav_empty $policy \
     legged_recovery_policy:=/workspace/molar/robot_lab_runtime/training/go2_get_up_roll_r2/policy \
     go2_perturbation_force_n:=$force go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2" \
    -- python3 scripts/screen_get_up.py --stand-height 0.32 --seconds 40 --drive 0.3 \
    > $D/results/$name.json 2> $W/$name.err < /dev/null
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done <<'CASES'
get-up-default-200 default 200
get-up-default-400 default 400
get-up-himloco-200 go2_himloco 200
CASES
echo "default ALLDONE" >> $D/progress.txt
