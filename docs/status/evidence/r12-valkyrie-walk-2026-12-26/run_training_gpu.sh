#!/bin/bash
# Trains Valkyrie from scratch on the GPU with 2048 robots, 147 million samples instead of the 10 million of r1.
# An untrained policy is symmetric, so the mirrored samples count from the start and the mirror loss keeps it so.
# Criteria are in README.md. Holds the physics lock.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-valkyrie-walk-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
source scripts/gpu_torch_env.sh || exit 1
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
out=/workspace/molar/robot_lab_runtime/training/valkyrie_walk_r4
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
python3 -m robot_lab_adapter.legged_train train --robot asset_val_description_valkyrie_sim --task walk \
  --device cuda --physics warp --envs 2048 --iterations 3000 --seed 1 --randomize --obs-noise 1.0 --latency-ms 20 \
  --single-axis 0.2 --init-std 0.5 --entropy 0.003 --tracking-variance 0.5 --mirror-samples --mirror-loss 0.5 \
  --out $out > $out.log 2>&1; echo "valkyrie r4 train exit $?"
python3 -m robot_lab_adapter.legged_train evaluate --policy-dir $out/policy --seconds 10 \
  --commands "0,0,0;0.3,0,0;0.6,0,0;-0.3,0,0;0,0.2,0;0,-0.2,0;0,0,0.5;0,0,-0.5;0.4,0,0.3" \
  --out $E/evaluate-r4.json > $E/evaluate-r4.log 2>&1; echo "valkyrie r4 measure exit $?"
python3 docs/status/evidence/r12-slope-training-2026-12-26/body_height.py $E/body-height-r4.json $out/policy --slopes 0 \
  > $E/body-height-r4.log 2>&1; echo "valkyrie r4 height exit $?"
