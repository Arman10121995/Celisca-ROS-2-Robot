#!/bin/bash
# ANYmal: continue anymal_walk_r2 at the model's present mass, then measure and drive both policies (predeclared; all runs count).
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-anymal-r3-2026-12-27
S=docs/status/evidence/r12-slope-training-2026-12-26/slope_tracking.py
T=/workspace/molar/robot_lab_runtime/training
R=${OUT:-/workspace/molar/robot_lab_runtime/r12-anymal-r3-20261227}; mkdir -p $R $E/results
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
note() { echo "$1 exit=$2 $(date -Is)" | tee -a $E/progress.txt; }
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $E/revision.txt

(
  source scripts/gpu_torch_env.sh || exit 1
  export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
  python3 $S $E/results/r2.json $T/anymal_walk_r2/policy --slopes 0 > $E/results/r2.log 2>&1
  note measure_r2 $?
  python3 -m robot_lab_adapter.legged_train train --robot asset_anymal --task walk --envs 2048 --device cuda --physics warp \
    --seed 1 --terrain rough --randomize --obs-noise 1.0 --latency-ms 20 --slow-share 0.3 --single-axis 0.3 \
    --tracking-variance 0.1 --entropy 0.001 --iterations 1000 --resume $T/anymal_walk_r2/checkpoints/latest.pt \
    --out $T/anymal_walk_r3 > $T/anymal_walk_r3.log 2>&1
  note train_r3 $?
  python3 $S $E/results/r3.json $T/anymal_walk_r3/policy --slopes 0 > $E/results/r3.log 2>&1
  note measure_r3 $?
) 9>&- < /dev/null

[ -s $T/anymal_walk_r3/policy/policy.onnx ] || { echo "no r3 policy"; exit 1; }
for cell in isaac:1 isaac:2 isaac:3 mujoco:1; do
  n=asset_anymal_r3_${cell%:*}_run${cell#*:}
  MODE=loc CHECK_ARGS=--strafe timeout --signal=INT --kill-after=60 1500 scripts/sim_drive_check.sh ${cell%:*} asset_anymal nav_empty \
    $R/$n.json allow_experimental_assets:=true legged_policy:=$T/anymal_walk_r3/policy > $R/$n.txt 2>&1 9>&- < /dev/null
  note $n $?
  cp $R/$n.json $E/results/ 2>/dev/null
done
echo ALLDONE
