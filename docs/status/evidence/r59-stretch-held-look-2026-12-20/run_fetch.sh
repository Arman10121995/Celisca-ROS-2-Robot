#!/bin/bash
# Stretch 3 camera fetch with the wrist (gripper D405) held-object measurement (2026-12-20).
# usage: run_case.sh <simulator> <label>

cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1
source install/setup.bash
export ROS_DOMAIN_ID=117
out=/workspace/molar/robot_lab_runtime/r59-stretch-held-look-20261220/fetch/$2
mkdir -p "$out"
git rev-parse HEAD > "$out/revision"; git diff HEAD > "$out/worktree.diff"; git diff HEAD -- src/robot_lab_bringup/scripts/urdf_pick_place.py > "$out/pick-node-vs-head.diff"; git diff src/robot_lab_bringup/scripts/urdf_pick_place.py | sha256sum > "$out/pick-node-worktree-diff.sha256"
sha256sum src/robot_lab_bringup/scripts/urdf_pick_place.py src/robot_lab_mujoco/python/robot_lab_mujoco/arm_pick_place.py >> "$out/pick-node-worktree-diff.sha256"
flock -w 3600 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
  timeout 1500 python3 scripts/run_with_launch.py --log "$out/launch.log" --launch \
    "robot_model:=asset_hello_stretch3 simulator:=$1 mode:=${MODE:-display} map_name:=${MAP:-mobile_fetch_lab} ${LAUNCH_EXTRA:-}" \
    -- bash -c "python3 docs/status/evidence/r59-stretch-grasp-2026-12-19/analysis/monitor.py $out/monitor.jsonl & M=\$!; python3 scripts/arm_pick_place_check.py --robot asset_hello_stretch3 --object ${OBJECT:-fetch_block} \
       --support ${SUPPORT:-drop_table} ${EXTRA:-} --ready-timeout 400 --task-timeout 900; r=\$?; kill \$M; exit \$r" > "$out/report.json" 2> "$out/check.err"
echo "exit $?" > "$out/exit.txt"
