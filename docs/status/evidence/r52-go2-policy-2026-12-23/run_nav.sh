#!/bin/bash
# Nav2 missions of the Go2 on go2_walk_r3, turning in place, at the source mass. Starts after the drive screens.
HERE=/workspace/molar/ros_ws/bumperbot_ws; W=/workspace/molar/robot_lab_runtime/go2-policy-20261223; export ROS_DOMAIN_ID=117
until grep -q SCREENSDONE $W/progress.txt 2>/dev/null; do sleep 20; done
R3=$HERE/docs/status/evidence/training-2026-10-19/go2_walk_r3/policy
for seed in 1 2 3; do for sim in isaac mujoco gazebo; do
  out=$W/nav-$sim-r3-$seed.json
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed" flock /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout --signal=INT 1800 $HERE/scripts/sim_nav_mission.sh $sim unitree_go2 nav_obstacle $out \
    legged_policy:=$R3 spin_in_place:=true > $out.run.log 2>&1
  echo "nav $sim r3 seed$seed exit $?" >> $W/progress.txt; sleep 3
done; done
echo NAVDONE >> $W/progress.txt
