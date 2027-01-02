#!/bin/bash
# Continues Valkyrie's training from iteration 2400 of r4, the stored checkpoint closest to its commands, in two
# stages with a narrower and narrower tolerance of the tracking rewards. Criteria are in README.md. Holds the physics lock.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-valkyrie-walk-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
source scripts/gpu_torch_env.sh || exit 1
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
stage() {  # RUN CHECKPOINT TOLERANCE
  local out=$T/valkyrie_walk_$1
  python3 -m robot_lab_adapter.legged_train train --robot asset_val_description_valkyrie_sim --task walk \
    --device cuda --physics warp --envs 2048 --iterations 1500 --seed 1 --randomize --obs-noise 1.0 --latency-ms 20 \
    --single-axis 0.2 --quiet-share 0.25 --entropy 0.001 --tracking-variance $3 --mirror-samples --mirror-loss 0.5 \
    --resume $2 --out $out > $out.log 2>&1; echo "valkyrie $1 train exit $?"
  [ -f $out/policy/policy.onnx ] || exit 1
  python3 -m robot_lab_adapter.legged_train evaluate --policy-dir $out/policy --seconds 10 \
    --commands "0,0,0;0.3,0,0;0.6,0,0;-0.3,0,0;0,0.2,0;0,-0.2,0;0,0,0.5;0,0,-0.5;0.4,0,0.3" \
    --out $E/evaluate-$1.json > $E/evaluate-$1.log 2>&1; echo "valkyrie $1 measure exit $?"
}
stage r5 $T/valkyrie_walk_r4/checkpoints/model_02400.pt 0.25
stage r6 $T/valkyrie_walk_r5/checkpoints/latest.pt 0.1
python3 docs/status/evidence/r12-slope-training-2026-12-26/body_height.py $E/body-height-r6.json $T/valkyrie_walk_r6/policy --slopes 0 \
  > $E/body-height-r6.log 2>&1; echo "valkyrie r6 height exit $?"
echo ALLDONE
