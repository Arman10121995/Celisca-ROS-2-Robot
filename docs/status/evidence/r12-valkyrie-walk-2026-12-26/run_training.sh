#!/bin/bash
# Trains Valkyrie's legs to walk on flat ground and measures the result in the trainer. The options are
# the OP3's (op3_walk_r4), which also walks to a gait clock, with 500 more iterations and up to 20 ms of delay.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-valkyrie-walk-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
out=/workspace/molar/robot_lab_runtime/training/valkyrie_walk_${RUN:-r1}
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
python3 -m robot_lab_adapter.legged_train train --robot asset_val_description_valkyrie_sim --task walk --envs 512 \
  --iterations ${ITERATIONS:-2000} --seed 1 --randomize --obs-noise 1.0 --latency-ms 20 --init-std 0.5 --single-axis 0.2 \
  $EXTRA --out $out > $out.log 2>&1; echo "valkyrie train exit $?"
python3 -m robot_lab_adapter.legged_train evaluate --policy-dir $out/policy --seconds 10 \
  --commands "0,0,0;0.3,0,0;0.6,0,0;-0.3,0,0;0,0.2,0;0,-0.2,0;0,0,0.5;0,0,-0.5;0.4,0,0.3" \
  --out $E/evaluate-${RUN:-r1}.json > $E/evaluate-${RUN:-r1}.log 2>&1; echo "valkyrie measure exit $?"
