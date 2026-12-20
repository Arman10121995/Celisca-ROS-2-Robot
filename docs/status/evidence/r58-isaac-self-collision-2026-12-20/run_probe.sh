#!/bin/bash
# One self-contact probe on Isaac: run_probe.sh <hand> <tag> '<variant json>'  (hand: leap | allegro)
DIR=$(cd "$(dirname "$0")" && pwd); RUN=/workspace/molar/robot_lab_runtime/r58-isaac-self-collision-20261220
PY=/workspace/molar/installs/IsaacSim-6.0.1/_build/linux-aarch64/release/python.sh; mkdir -p "$DIR/results"
# The runtime's preloads (Isaac's own nvJitLink before the host's), as isaac_spawner sets them.
export LD_PRELOAD=$(PYTHONPATH=/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_utils python3 -c "from robot_lab_utils.isaac_env import isaac_preload_libraries as p; print(p('$PY'))")
export ACCEPT_EULA=YES OMNI_KIT_ACCEPT_EULA=YES
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout 900 "$PY" "$DIR/self_contact_probe.py" \
  "$RUN/urdf/$1.urdf" "$RUN/urdf/$1-contract.json" "$DIR/results/$1-$2.json" "$3" > "$RUN/$1-$2.log" 2>&1
echo "$1-$2 exit=$? $(date -Is)" >> "$DIR/progress.txt"
[ -s "$DIR/results/$1-$2.json" ] || echo "$1-$2 NO-OUTPUT" >> "$DIR/progress.txt"
