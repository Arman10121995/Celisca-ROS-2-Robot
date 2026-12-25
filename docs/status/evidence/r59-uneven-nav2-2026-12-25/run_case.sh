#!/bin/bash
# usage: run_case.sh <robot> <simulator> <round> [map]
# One loaded fetch in Navigation mode; the report and the receipt go to results/<map>/<round>/.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=117
map=${4:-mobile_fetch_lab_uneven}
here=docs/status/evidence/r59-uneven-nav2-2026-12-25
out=$here/results/$map/$3
logs=/workspace/molar/robot_lab_runtime/uneven-nav2-20261225/$map-$3
mkdir -p "$out" "$logs"
case $1 in asset_hello_stretch3) probe=joint_head_pan ;; *) probe=head_1_joint ;; esac
flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
  timeout --signal=INT 1500 python3 scripts/run_with_launch.py --log "$logs/$1-$2.log" --launch \
    "robot_model:=$1 simulator:=$2 mode:=nav map_name:=$map allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_check.py --robot "$1" --object fetch_block --support drop_table \
       --transit nav2 --probe-interlock --probe-joint $probe --ready-timeout 400 --task-timeout 900 \
    > "$out/$1-$2.json" 2> "$logs/$1-$2.err" < /dev/null
code=$?
echo "$3 $map $1 $2 exit=$code $(date -Is)" >> $here/progress.txt
receipt=$(python3 -c "import json,sys; print((json.load(open(sys.argv[1])).get('result') or {}).get('receipt') or '')" "$out/$1-$2.json")
[ -f "$receipt" ] && cp "$receipt" "$out/$1-$2-receipt.json"
exit $code
