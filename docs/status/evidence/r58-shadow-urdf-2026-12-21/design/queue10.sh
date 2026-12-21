#!/bin/bash
D=/workspace/molar/.tmp/claude-1000/-workspace-molar-ros-ws-bumperbot-ws/7b33972f-1908-4335-b9c0-2b5aaf81d855/scratchpad/shadow
while [ ! -f $D/queue9.done ]; do sleep 20; done
cd /workspace/molar/ros_ws/bumperbot_ws; source scripts/ssd_env.sh >/dev/null 2>&1
D=/workspace/molar/.tmp/claude-1000/-workspace-molar-ros-ws-bumperbot-ws/7b33972f-1908-4335-b9c0-2b5aaf81d855/scratchpad/shadow
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock bash -c "
  cd /workspace/molar/ros_ws/bumperbot_ws && PYTHONPATH=src/robot_lab_utils:\$PYTHONPATH python3 -m pytest -q -p no:cacheprovider src/robot_lab_utils/test/test_shadow_bench.py > $D/pytest10.txt 2>&1
  cd $D && timeout 7200 python3 s10.py s10.jsonl > /dev/null 2>&1; echo done > $D/queue10.done"
