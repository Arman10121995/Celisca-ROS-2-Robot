#!/bin/bash
# Nav2 missions of the Go2 on go2_moe_cts, turning in place, with the r3 missions' map, seeds and checks.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; export ROS_DOMAIN_ID=117
P=/workspace/molar/robot_lab_runtime/go2-rl-lab-policy/go2_moe_cts
W=/workspace/molar/robot_lab_runtime/go2-moe-cts-walk-20261223; mkdir -p $W
for seed in 1 2 3; do for sim in isaac mujoco gazebo; do
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed" flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh $sim unitree_go2 nav_obstacle $D/results/nav-$sim-$seed.json \
    legged_policy:=$P spin_in_place:=true > $W/nav-$sim-$seed.run.log 2>&1
  echo "nav $sim seed=$seed exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done; done
