#!/bin/bash
# R3.6: repeats the 11 arm screens that failed on 2026-12-27, after the corrections in README.md.
HERE=/workspace/molar/ros_ws/bumperbot_ws; cd "$HERE" || exit 1
RUN=/workspace/molar/robot_lab_runtime/r36-lab-servos-20261227-r2; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
colcon build --packages-select robot_lab_mujoco robot_lab_isaac > "$RUN/build.log" 2>&1 9>&- || exit 1
git rev-parse HEAD > "$RUN/revision.txt"; git status --short >> "$RUN/revision.txt"
R2=asset_r2_description
for case in mujoco:${R2}_r2c_sim_upperbody_dynamics mujoco:${R2}_r2b_sim_upperbody_dynamics \
    mujoco:${R2}_r2c5_dynamics mujoco:${R2}_r2_left_gripper mujoco:asset_pr2 pybullet:${R2}_r2_left_gripper \
    isaac:${R2}_r2c_sim_upperbody_dynamics isaac:${R2}_r2b_sim_upperbody_dynamics \
    isaac:${R2}_r2c5_dynamics isaac:${R2}_r2_left_gripper isaac:asset_pr2; do
  simulator=${case%%:*} robot=${case#*:} name=${case%%:*}_${case#*:}
  # 9>&-: a leftover process must not keep the lock.
  timeout --signal=INT --kill-after=60 1800 python3 scripts/run_with_launch.py --log "$RUN/$name.launch.log" \
    --launch "simulator:=$simulator robot_model:=$robot mode:=display map_name:=nav_empty gui:=false start_rviz:=false" \
    -- python3 scripts/screen_urdf_arm.py --settle-timeout 60 > "$RUN/$name.txt" 2>&1 < /dev/null 9>&-
  echo "$name exit=$? $(date -Is)" | tee -a "$RUN/progress.txt"; sleep 5
done
echo ALLDONE | tee -a "$RUN/progress.txt"
