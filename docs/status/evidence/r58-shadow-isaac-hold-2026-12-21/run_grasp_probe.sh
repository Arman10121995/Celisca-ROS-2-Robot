#!/bin/bash
# One Isaac grasp screen: run_grasp_probe.sh <screen>, candidates from grasp_variants.py, on the provisioned bench.
DIR=$(cd "$(dirname "$0")" && pwd); RUN=/workspace/molar/robot_lab_runtime/r58-shadow-isaac-hold-20261221; HERE=/workspace/molar/ros_ws/bumperbot_ws
PY=/workspace/molar/installs/IsaacSim-6.0.1/_build/linux-aarch64/release/python.sh; mkdir -p "$DIR/results/screens"
MODEL=$(python3 -c "import json; print(json.load(open('$RUN/provision.json'))['description'])")
cp "$MODEL" "$RUN/urdf/shadow-armature.urdf"
PYTHONPATH=$HERE/src/robot_lab_utils python3 -c "
import json; from robot_lab_utils import shadow_bench
json.dump(shadow_bench.articulation(open('$RUN/urdf/shadow-armature.urdf').read()), open('$RUN/urdf/shadow-armature-contract.json', 'w'), indent=1)"
PYTHONPATH=$HERE/src/robot_lab_utils python3 "$DIR/grasp_variants.py" "$1" "$RUN/screen-$1.json"
export LD_PRELOAD=$(PYTHONPATH=$HERE/src/robot_lab_utils python3 -c "from robot_lab_utils.isaac_env import isaac_preload_libraries as p; print(p('$PY'))")
export ACCEPT_EULA=YES OMNI_KIT_ACCEPT_EULA=YES
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout 2400 "$PY" "$DIR/grasp_probe.py" \
  "$RUN/urdf/shadow-armature.urdf" "$RUN/urdf/shadow-armature-contract.json" "$DIR/results/screens/$1.json" \
  "$(cat $RUN/screen-$1.json)" > "$RUN/screen-$1.log" 2>&1
echo "screen-$1 exit=$? $(date -Is)" >> "$DIR/progress.txt"
