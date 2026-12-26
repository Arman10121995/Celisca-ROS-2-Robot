#!/bin/bash
# R3.6: MuJoCo joint screen of Valkyrie again. The first one ended at the
# launcher's 30-minute limit and kept nothing, so this one saves every joint.
HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=${OUT:-/workspace/molar/robot_lab_runtime/r36-valkyrie-20261226-mujoco2}; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git -C "$HERE" rev-parse HEAD > "$RUN/revision.txt"; git -C "$HERE" status --short >> "$RUN/revision.txt"
name=mujoco_asset_val_description_valkyrie_sim
timeout --signal=INT --kill-after=60 7200 python3 "$HERE/scripts/run_with_launch.py" --timeout 6600 --log "$RUN/$name.launch.log" \
  --launch "simulator:=mujoco robot_model:=asset_val_description_valkyrie_sim mode:=display map_name:=nav_empty gui:=false start_rviz:=false" \
  -- python3 "$HERE/scripts/screen_urdf_arm.py" --settle-timeout 30 --progress "$RUN/$name.progress.json" > "$RUN/$name.txt" 2>&1 9>&-
echo "$name exit=$? $(date -Is)" | tee -a "$RUN/progress.txt"
