#!/bin/bash
# Hill policies with a tenth of the trainer's entropy bonus (README, "Why the first runs failed").
# The Go2 and the A1 both start from the Go2's rough-terrain run go2_rough_r1, whose network walks the
# A1 too (same 45 observations and 12 actions); the G1 starts from scratch with the looser default speed reward.
# Same hills and measurement as run_training.sh. The deployed policy is measured first if it was not yet.
# run_training_low_entropy.sh [go2|a1|g1 ...]; holds the physics lock, one policy at a time.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar
COMMON="--task walk --envs 512 --seed 1 --terrain slopes --slope-deg 25 --curriculum
  --randomize --obs-noise 1.0 --latency-ms 20 --slow-share 0.3"
TIGHT="--tracking-variance 0.1 --single-axis 0.3 --entropy 0.001 --resume $T/go2_rough_r1/checkpoints/latest.pt"
for robot in ${@:-a1 go2 g1}; do
  case $robot in
    go2) name=unitree_go2; run=r1; iterations=1500; options=$TIGHT; before="$P/go2_moe_cts $P/go2_himloco $T/go2_rough_r1/policy";;
    a1) name=unitree_a1; run=r2; iterations=1500; options=$TIGHT; before=$P/a1_legged_gym;;
    g1) name=unitree_g1_29dof; run=r1; iterations=3000; options="--single-axis 0.2 --init-std 0.5 --entropy 0.003"; before="$P/g1_robomimic_locomotion $T/g1_walk_r1/policy";;
    *) echo "unknown $robot"; continue;;
  esac
  out=$T/${robot}_slopes_$run
  exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
  if [ ! -s $E/$robot-deployed.json ]; then
    python3 $E/slope_tracking.py $E/$robot-deployed.json $before > $E/$robot-deployed.log 2>&1; echo "$robot deployed exit $?"
  fi
  python3 -m robot_lab_adapter.legged_train train --robot $name $COMMON $options --iterations ${ITERATIONS:-$iterations} --out $out > $out.log 2>&1; echo "$robot train exit $?"
  python3 $E/slope_tracking.py $E/$robot-$run.json $out/policy > $E/$robot-$run.log 2>&1; echo "$robot measure exit $?"
  exec 9>&-
done
