#!/bin/bash
# Fifth B2 hill run: r4 continued with a penalty on fast landings (--soft-landing). Then speed tracking, body height
# and landing speed. The rules are in README.md. Holds the physics lock.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-b2-soft-landing-2027-01-01; J=docs/status/evidence/r12-slope-training-2026-12-26
G=docs/status/evidence/r12-b2-gait-reward-2027-01-01
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
T=/workspace/molar/robot_lab_runtime/training; out=$T/b2_slopes_r5
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar/b2_robot_lab
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
( source scripts/gpu_torch_env.sh || exit 1
  python3 -m robot_lab_adapter.legged_train train --robot unitree_b2 --task walk --seed 1 --envs 2048 --device cuda --physics warp \
    --iterations ${ITERATIONS:-1500} --terrain slopes --slope-deg 25 --curriculum --randomize --obs-noise 1.0 --latency-ms 20 \
    --tracking-variance 0.1 --single-axis 0.3 --slow-share 0.3 --entropy 0.001 --init-onnx $P/policy.onnx \
    --resume $T/b2_slopes_r4/checkpoints/model_03000.pt \
    --sticking-contacts --gait-reward 0.45 --soft-landing 1.0 --mirror-loss 0.5 --critic-warmup 50 --out $out > $out.log 2>&1 ); echo "train exit $?"
[ -f $out/policy/policy.onnx ] || exit 1
export OMP_NUM_THREADS=1
python3 $J/slope_tracking.py $E/r5-tracking.json $out/policy --sticking-contacts > $E/r5-tracking.log 2>&1; echo "tracking exit $?"
python3 $J/body_height.py $E/r5-height.json $out/policy --sticking-contacts > $E/r5-height.log 2>&1; echo "height exit $?"
python3 $G/landing_speed.py $out/policy 2>/dev/null > $E/landing_speed.txt; echo "landing exit $?"
echo ALLDONE
