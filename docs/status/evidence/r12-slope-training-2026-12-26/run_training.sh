#!/bin/bash
# Hill policies: the B2 from its own deployed policy, the Go2 from its rough-terrain run.
# Measures the deployed policies (Go2: go2_moe_cts, its default, and two older ones) first, then each trained one, on the same hills.
# run_training.sh [b2|go2 ...]; holds the physics lock, one policy at a time.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar
COMMON="--task walk --envs 512 --iterations ${ITERATIONS:-1500} --seed 1 --terrain slopes --slope-deg 25 --curriculum
  --randomize --obs-noise 1.0 --latency-ms 20 --tracking-variance 0.1 --single-axis 0.3 --slow-share 0.3"
for robot in ${@:-b2 go2}; do
  exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
  case $robot in
    b2) base=$P/b2_robot_lab; name=unitree_b2; start="--init-onnx $base/policy.onnx --critic-warmup 50 --learning-rate 3e-4"; before=$base;;
    go2) base=$P/go2_himloco; name=unitree_go2; start="--resume $T/go2_rough_r1/checkpoints/latest.pt"; before="$P/go2_moe_cts $base $T/go2_rough_r1/policy";;
    *) echo "unknown $robot"; continue;;
  esac
  out=$T/${robot}_slopes_r1
  python3 $E/slope_tracking.py $E/$robot-deployed.json $before > $E/$robot-deployed.log 2>&1; echo "$robot deployed exit $?"
  python3 -m robot_lab_adapter.legged_train train --robot $name $COMMON $start --out $out > $out.log 2>&1; echo "$robot train exit $?"
  python3 $E/slope_tracking.py $E/$robot-r1.json $out/policy > $E/$robot-r1.log 2>&1; echo "$robot measure exit $?"
  exec 9>&-
done
