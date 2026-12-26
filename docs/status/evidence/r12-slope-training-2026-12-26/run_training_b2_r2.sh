#!/bin/bash
# Second B2 hill run. r1 followed commands best near iteration 450; after that its action noise
# kept growing (0.36 to 0.65) and it got worse. r2 continues from iteration 450 with a tenth of the
# entropy bonus. The r1 iteration-450 policy is measured too. Same hills and measurement as run_training.sh.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar  # --init-onnx only keeps r1's raw inputs; --resume then loads its weights
start=$T/b2_slopes_r1/checkpoints/model_00450.pt; out=$T/b2_slopes_r2
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
python3 -m robot_lab_adapter.legged_train export --checkpoint $start --out $T/b2_slopes_r1/policy_450 &&
  python3 $E/slope_tracking.py $E/b2-r1-450.json $T/b2_slopes_r1/policy_450 > $E/b2-r1-450.log 2>&1; echo "b2 r1-450 measure exit $?"
python3 -m robot_lab_adapter.legged_train train --robot unitree_b2 --task walk --envs 512 --iterations ${ITERATIONS:-1500} --seed 1 \
  --terrain slopes --slope-deg 25 --curriculum --randomize --obs-noise 1.0 --latency-ms 20 --tracking-variance 0.1 \
  --single-axis 0.3 --slow-share 0.3 --init-onnx $P/b2_robot_lab/policy.onnx --resume $start --entropy 0.001 --out $out > $out.log 2>&1; echo "b2 r2 train exit $?"
python3 $E/slope_tracking.py $E/b2-r2.json $out/policy > $E/b2-r2.log 2>&1; echo "b2 r2 measure exit $?"
