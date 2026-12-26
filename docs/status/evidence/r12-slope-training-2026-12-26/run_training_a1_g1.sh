#!/bin/bash
# Hill policies for the A1 (from scratch) and the G1 (from its own flat-floor run g1_walk_r1).
# Same hills, settings and measurement as run_training.sh; the deployed policy is measured first.
# G1 only on request: g1_walk_r1 falls on about half of its 15 deg starts, a weak place to begin.
# run_training_a1_g1.sh [a1|g1 ...]; holds the physics lock, one policy at a time.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar
COMMON="--task walk --envs 512 --seed 1 --terrain slopes --slope-deg 25 --curriculum
  --randomize --obs-noise 1.0 --latency-ms 20 --tracking-variance 0.1 --single-axis 0.3 --slow-share 0.3"
for robot in ${@:-a1}; do
  exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
  case $robot in
    a1) name=unitree_a1; start=""; iterations=3000; before="$P/a1_legged_gym";;
    g1) name=unitree_g1_29dof; start="--resume $T/g1_walk_r1/checkpoints/latest.pt"; iterations=1500; before="$P/g1_robomimic_locomotion $T/g1_walk_r1/policy";;
    *) echo "unknown $robot"; continue;;
  esac
  out=$T/${robot}_slopes_r1
  python3 $E/slope_tracking.py $E/$robot-deployed.json $before > $E/$robot-deployed.log 2>&1; echo "$robot deployed exit $?"
  python3 -m robot_lab_adapter.legged_train train --robot $name $COMMON $start --iterations ${ITERATIONS:-$iterations} --out $out > $out.log 2>&1; echo "$robot train exit $?"
  python3 $E/slope_tracking.py $E/$robot-r1.json $out/policy > $E/$robot-r1.log 2>&1; echo "$robot measure exit $?"
  exec 9>&-
done
