#!/bin/bash
# Fourth B2 hill run: from the deployed policy, with Isaac Lab's Spot gait rewards (--gait-reward), the contacts the
# launch uses and a mirror loss. Then speed tracking and body height of the deployed and the new policy.
# The rules are in README.md. Holds the physics lock.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-b2-gait-reward-2027-01-01; J=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar/b2_robot_lab
out=/workspace/molar/robot_lab_runtime/training/b2_slopes_r4
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
judge() { # name policy
  OMP_NUM_THREADS=1 python3 $J/slope_tracking.py $E/$1-tracking.json "$2" --sticking-contacts > $E/$1-tracking.log 2>&1; echo "$1 tracking exit $?"
  OMP_NUM_THREADS=1 python3 $J/body_height.py $E/$1-height.json "$2" --sticking-contacts > $E/$1-height.log 2>&1; echo "$1 height exit $?"
}
judge deployed $P
( source scripts/gpu_torch_env.sh || exit 1
  python3 -m robot_lab_adapter.legged_train train --robot unitree_b2 --task walk --seed 1 --envs 2048 --device cuda --physics warp \
    --iterations ${ITERATIONS:-3000} --terrain slopes --slope-deg 25 --curriculum --randomize --obs-noise 1.0 --latency-ms 20 \
    --tracking-variance 0.1 --single-axis 0.3 --slow-share 0.3 --entropy 0.001 --init-onnx $P/policy.onnx \
    --sticking-contacts --gait-reward 0.45 --mirror-loss 0.5 --critic-warmup 50 --out $out > $out.log 2>&1 ); echo "train exit $?"
[ -f $out/policy/policy.onnx ] && judge r4 $out/policy
echo ALLDONE
