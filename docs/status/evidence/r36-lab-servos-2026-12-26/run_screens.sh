#!/bin/bash
# R3.6: arm screens of R2's upper bodies and foot gripper and of PR2's upper body on lab servos.
# Usage: run_screens.sh [simulator ...]   (default: mujoco pybullet isaac)
HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=${OUT:-/workspace/molar/robot_lab_runtime/r36-lab-servos-20261226}; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git -C "$HERE" rev-parse HEAD > "$RUN/revision.txt"; git -C "$HERE" status --short >> "$RUN/revision.txt"
screen() { local simulator=$1 robot=$2 name=${1}_$2
  # 9>&-: a leftover process must not keep the lock.
  timeout --signal=INT --kill-after=60 1800 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/$name.launch.log" \
    --launch "simulator:=$simulator robot_model:=$robot mode:=display map_name:=nav_empty gui:=false start_rviz:=false" \
    -- python3 "$HERE/scripts/screen_urdf_arm.py" --settle-timeout 60 > "$RUN/$name.txt" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" | tee -a "$RUN/progress.txt"; sleep 5
}
for simulator in ${*:-mujoco pybullet isaac}; do
  for robot in ${ROBOTS:-asset_r2_description_r2c_sim_upperbody_dynamics asset_r2_description_r2b_sim_upperbody_dynamics \
      asset_r2_description_r2c5_dynamics asset_r2_description_r2_left_gripper asset_pr2}; do
    screen "$simulator" "$robot"
  done
done
echo ALLDONE | tee -a "$RUN/progress.txt"
