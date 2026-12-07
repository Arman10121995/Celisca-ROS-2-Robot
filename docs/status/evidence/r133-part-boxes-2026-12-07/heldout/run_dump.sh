#!/bin/bash
source /workspace/molar/ros_ws/bumperbot_ws/scripts/ssd_env.sh >/dev/null 2>&1; source /workspace/molar/ros_ws/bumperbot_ws/install/setup.bash
cd /workspace/molar/ros_ws/bumperbot_ws
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock python3 scripts/evaluate_vacuum_detector.py --model /workspace/molar/robot_lab_runtime/vacuum-camera-model3-20261117/vacuum_detector.pt   --data /workspace/molar/robot_lab_runtime/r133-implementation-20261112/dataset-1 --data /workspace/molar/robot_lab_runtime/vacuum-camera-data-20261115 --data /workspace/molar/robot_lab_runtime/vacuum-camera-data2-20261115   --score 0.5 --out /workspace/molar/robot_lab_runtime/vacuum-sock-threshold-20261207/model3-s0.50.json --dump /workspace/molar/robot_lab_runtime/vacuum-sock-threshold-20261207/dump-s0.50.json
echo exit=$? > /workspace/molar/robot_lab_runtime/vacuum-sock-threshold-20261207/done.txt
