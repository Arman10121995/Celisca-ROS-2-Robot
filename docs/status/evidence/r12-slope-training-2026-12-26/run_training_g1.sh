#!/bin/bash
# Trains the G1 from scratch on the GPU with Unitree's own rewards for its 29 joints
# (WALK_TASKS in legged_training.py) and mirrored samples, instead of the g1 case of
# run_training_gpu.sh. Criteria are in README.md. Holds the physics lock.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
source scripts/gpu_torch_env.sh || exit 1
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar
out=$T/g1_slopes_r1
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
python3 $E/slope_tracking.py $E/g1-deployed.json $P/g1_robomimic_locomotion $T/g1_walk_r1/policy > $E/g1-deployed.log 2>&1; echo "g1 deployed exit $?"
python3 -m robot_lab_adapter.legged_train train --robot unitree_g1_29dof --task walk --envs 2048 --device cuda --physics warp \
  --iterations 3000 --seed 1 --terrain slopes --slope-deg 25 --curriculum --randomize --obs-noise 1.0 --latency-ms 20 \
  --single-axis 0.2 --slow-share 0.3 --init-std 0.5 --entropy 0.003 --tracking-variance 0.5 --mirror-samples --mirror-loss 0.5 \
  --out $out > $out.log 2>&1; echo "g1 train exit $?"
python3 $E/slope_tracking.py $E/g1-r1.json $out/policy > $E/g1-r1.log 2>&1; echo "g1 measure exit $?"
python3 $E/body_height.py $E/body-height-g1-r1.json $out/policy > $E/body-height-g1-r1.log 2>&1; echo "g1 height exit $?"
