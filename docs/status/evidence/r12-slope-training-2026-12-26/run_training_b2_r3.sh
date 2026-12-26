#!/bin/bash
# Third B2 hill run. r2 follows forward and turning commands well but stands still when told to go
# backward, sideways or at 0.2 m/s. First r2 is measured with and without its training noise. r3 then
# continues from r2 with a quarter of the robots on 0.4 times the noise, so that standing still costs
# reward there, and with left/right mirrored samples. Otherwise the settings of r2.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar  # --init-onnx only keeps the raw inputs; --resume then loads r2's weights
out=$T/b2_slopes_r3
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
python3 $E/noise_tracking.py $E/b2-r2-noise.json $T/b2_slopes_r2 > $E/b2-r2-noise.log 2>&1; echo "b2 r2 noise measure exit $?"
python3 -m robot_lab_adapter.legged_train train --robot unitree_b2 --task walk --envs 512 --iterations ${ITERATIONS:-1500} --seed 1 \
  --terrain slopes --slope-deg 25 --curriculum --randomize --obs-noise 1.0 --latency-ms 20 --tracking-variance 0.1 \
  --single-axis 0.3 --slow-share 0.3 --init-onnx $P/b2_robot_lab/policy.onnx --resume $T/b2_slopes_r2/checkpoints/latest.pt \
  --entropy 0.001 --quiet-share 0.25 --mirror-samples --out $out > $out.log 2>&1; echo "b2 r3 train exit $?"
python3 $E/slope_tracking.py $E/b2-r3.json $out/policy > $E/b2-r3.log 2>&1; echo "b2 r3 measure exit $?"
