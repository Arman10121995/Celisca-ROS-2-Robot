#!/bin/bash
cd /workspace/molar/ros_ws/bumperbot_ws; source scripts/ssd_env.sh >/dev/null 2>&1
D=/workspace/molar/.tmp/claude-1000/-workspace-molar-ros-ws-bumperbot-ws/7b33972f-1908-4335-b9c0-2b5aaf81d855/scratchpad/shadow
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock bash -c "
  cd /workspace/molar/ros_ws/bumperbot_ws && PYTHONPATH=src/robot_lab_utils:\$PYTHONPATH python3 -m pytest -q -p no:cacheprovider src/robot_lab_utils/test/test_shadow_bench.py > $D/pytest2.txt 2>&1
  cd $D && RATE=240 timeout 2400 python3 s4.py s4-240.jsonl > /dev/null 2>&1; RATE=480 timeout 2400 python3 s4.py s4-480.jsonl > /dev/null 2>&1
  echo done > $D/queue2.done"
