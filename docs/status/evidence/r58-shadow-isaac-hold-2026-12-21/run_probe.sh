#!/bin/bash
# One Home-hold probe on Isaac: run_probe.sh <tag> '<variant json>'
DIR=$(cd "$(dirname "$0")" && pwd); RUN=/workspace/molar/robot_lab_runtime/r58-shadow-isaac-hold-20261221
PY=/workspace/molar/installs/IsaacSim-6.0.1/_build/linux-aarch64/release/python.sh; mkdir -p "$DIR/results"
# The runtime's preloads (Isaac's own nvJitLink before the host's), as isaac_spawner sets them.
export LD_PRELOAD=$(PYTHONPATH=/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_utils python3 -c "from robot_lab_utils.isaac_env import isaac_preload_libraries as p; print(p('$PY'))")
export ACCEPT_EULA=YES OMNI_KIT_ACCEPT_EULA=YES
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout 900 "$PY" "$DIR/hold_probe.py" \
  "$RUN/urdf/shadow.urdf" "$RUN/urdf/shadow-contract.json" "$DIR/results/$1.json" "$2" > "$RUN/$1.log" 2>&1
echo "$1 exit=$? $(date -Is)" >> "$DIR/progress.txt"
[ -s "$DIR/results/$1.json" ] || echo "$1 NO-OUTPUT" >> "$DIR/progress.txt"
