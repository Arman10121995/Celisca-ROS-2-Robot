#!/bin/bash
# Repeats Valkyrie's run r6 with one change: both networks get the last 15 observations and the critic also the true
# speed. Criteria are in README.md. Holds the physics lock.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-valkyrie-walk-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
source scripts/gpu_torch_env.sh || exit 1
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training; out=$T/valkyrie_walk_r7
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
/usr/bin/grep -q -- "--critic-velocity" src/robot_lab_adapter/robot_lab_adapter/legged_train.py || { echo "TRAINER OPTIONS MISSING"; exit 1; }
python3 -m robot_lab_adapter.legged_train train --robot asset_val_description_valkyrie_sim --task walk \
  --device cuda --physics warp --envs 2048 --iterations 1500 --seed 1 --randomize --obs-noise 1.0 --latency-ms 20 \
  --single-axis 0.2 --quiet-share 0.25 --entropy 0.001 --tracking-variance 0.1 --mirror-samples --mirror-loss 0.5 \
  --history 15 --critic-velocity --resume $T/valkyrie_walk_r5/checkpoints/latest.pt --out $out > $out.log 2>&1; echo "valkyrie r7 train exit $?"
[ -f $out/policy/policy.onnx ] || exit 1
python3 -m robot_lab_adapter.legged_train evaluate --policy-dir $out/policy --seconds 10 \
  --commands "0,0,0;0.3,0,0;0.6,0,0;-0.3,0,0;0,0.2,0;0,-0.2,0;0,0,0.5;0,0,-0.5;0.4,0,0.3" \
  --out $E/evaluate-r7.json > $E/evaluate-r7.log 2>&1; echo "valkyrie r7 measure exit $?"
python3 docs/status/evidence/r12-slope-training-2026-12-26/body_height.py $E/body-height-r7.json $out/policy --slopes 0 \
  > $E/body-height-r7.log 2>&1; echo "valkyrie r7 height exit $?"
python3 $E/compare_checkpoints.py $E/evaluate-r5.json $E/evaluate-r6.json $E/evaluate-r7.json
echo ALLDONE
