#!/bin/bash
# Continues Valkyrie's training from iteration 550 of the first run, which balances but runs forward whatever
# the command. Stage r2 widens the tolerance of the tracking rewards, so that a robot 1 m/s off still earns more
# for getting closer; stage r3 returns to the usual tolerance. Both use little entropy and mirrored samples.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-valkyrie-walk-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
T=/workspace/molar/robot_lab_runtime/training
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
stage() {  # RUN CHECKPOINT ITERATIONS [options]
  local out=$T/valkyrie_walk_$1 run=$1 from=$2 iterations=$3; shift 3
  python3 -m robot_lab_adapter.legged_train train --robot asset_val_description_valkyrie_sim --task walk --envs 512 \
    --iterations $iterations --seed 1 --randomize --obs-noise 1.0 --latency-ms 20 --single-axis 0.2 --entropy 0.001 \
    --mirror-samples --resume $from "$@" --out $out > $out.log 2>&1; echo "valkyrie $run train exit $?"
  python3 -m robot_lab_adapter.legged_train evaluate --policy-dir $out/policy --seconds 10 \
    --commands "0,0,0;0.3,0,0;0.6,0,0;-0.3,0,0;0,0.2,0;0,-0.2,0;0,0,0.5;0,0,-0.5;0.4,0,0.3" \
    --out $E/evaluate-$run.json > $E/evaluate-$run.log 2>&1; echo "valkyrie $run measure exit $?"
}
stage r2 $T/valkyrie_walk_r1/checkpoints/model_00550.pt 1000 --tracking-variance 1.0
stage r3 $T/valkyrie_walk_r2/checkpoints/latest.pt 700
