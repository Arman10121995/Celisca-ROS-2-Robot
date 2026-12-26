#!/bin/bash
# The trainings of run_training_low_entropy.sh with the physics and the update on the GPU
# (legged_train --device cuda --physics warp) and 2048 robots instead of 512.
# a1 repeats a1-r2 (trained on the CPU) as a check of the GPU physics; the measurement runs on the CPU in both cases.
# run_training_gpu.sh a1|go2|g1; holds the physics lock for one policy.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
source scripts/gpu_torch_env.sh || exit 1
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar
COMMON="--task walk --envs 2048 --device cuda --physics warp --seed 1 --terrain slopes --slope-deg 25 --curriculum
  --randomize --obs-noise 1.0 --latency-ms 20 --slow-share 0.3"
TIGHT="--tracking-variance 0.1 --single-axis 0.3 --entropy 0.001 --resume $T/go2_rough_r1/checkpoints/latest.pt"
robot=$1
case $robot in
  go2) name=unitree_go2; run=r1; iterations=1500; options=$TIGHT; before="$P/go2_moe_cts $P/go2_himloco $T/go2_rough_r1/policy";;
  a1) name=unitree_a1; run=r3; iterations=1500; options=$TIGHT; before=$P/a1_legged_gym;;
  g1) name=unitree_g1_29dof; run=r1; iterations=3000; options="--single-axis 0.2 --init-std 0.5 --entropy 0.003"; before="$P/g1_robomimic_locomotion $T/g1_walk_r1/policy";;
  *) echo "unknown $robot"; exit 2;;
esac
out=$T/${robot}_slopes_$run
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
if [ ! -s $E/$robot-deployed.json ]; then
  python3 $E/slope_tracking.py $E/$robot-deployed.json $before > $E/$robot-deployed.log 2>&1; echo "$robot deployed exit $?"
fi
python3 -m robot_lab_adapter.legged_train train --robot $name $COMMON $options --iterations $iterations --out $out > $out.log 2>&1; echo "$robot train exit $?"
python3 $E/slope_tracking.py $E/$robot-$run.json $out/policy > $E/$robot-$run.log 2>&1; echo "$robot measure exit $?"
