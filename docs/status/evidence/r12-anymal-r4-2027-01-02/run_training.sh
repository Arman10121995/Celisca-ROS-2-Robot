#!/bin/bash
# ANYmal from scratch with the B2's recipe in two stages, then speed tracking, body height, landing speed, uphill.py,
# three Isaac and one MuJoCo drive check, and the rules in README.md. Holds the physics lock.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-anymal-r4-2027-01-02; J=docs/status/evidence/r12-slope-training-2026-12-26
G=docs/status/evidence/r12-b2-gait-reward-2027-01-01; U=docs/status/evidence/r12-uphill-2027-01-02
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
T=/workspace/molar/robot_lab_runtime/training; R=/workspace/molar/robot_lab_runtime/r12-anymal-r4-20270102; mkdir -p $R
note() { echo "$1 exit=$2 $(date -Is)" | tee -a $E/progress.txt; }
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $E/revision.txt
(
  export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH
  ( source scripts/gpu_torch_env.sh || exit 1
    common="--robot asset_anymal --task walk --seed 1 --envs 2048 --device cuda --physics warp --terrain slopes --slope-deg 25
      --curriculum --randomize --obs-noise 1.0 --latency-ms 10 --sticking-contacts --gait-reward 0.05 --soft-landing 0.33 --mirror-loss 0.5"
    python3 -m robot_lab_adapter.legged_train train $common --iterations 1500 --out $T/anymal_r4_stage1 > $T/anymal_r4_stage1.log 2>&1
    note stage1 $?
    python3 -m robot_lab_adapter.legged_train train $common --iterations 1500 --resume $T/anymal_r4_stage1/checkpoints/latest.pt \
      --tracking-variance 0.1 --single-axis 0.3 --slow-share 0.3 --entropy 0.001 --out $T/anymal_r4 > $T/anymal_r4.log 2>&1
    note stage2 $? )
  p=$T/anymal_r4/policy; [ -f $p/policy.onnx ] || exit 1
  export OMP_NUM_THREADS=1 PYTHONPATH=$PWD/src/robot_lab_mujoco/python:$PYTHONPATH:/home/molar1/bumperbot_ws/.venv/lib/python3.10/site-packages
  python3 $J/slope_tracking.py $E/r4-tracking.json $p --sticking-contacts > $E/r4-tracking.log 2>&1; note tracking $?
  python3 $J/body_height.py $E/r4-height.json $p --sticking-contacts > $E/r4-height.log 2>&1; note height $?
  python3 $G/landing_speed.py $p 2>/dev/null > $E/landing_speed.txt; note landing $?
  python3 $U/uphill.py $E/r4-uphill.json asset_anymal $p > $E/r4-uphill.log 2>&1; note uphill $?
) 9>&- < /dev/null
[ -f $T/anymal_r4/policy/policy.onnx ] || { echo "no r4 policy"; exit 1; }
for cell in isaac:1 isaac:2 isaac:3 mujoco:1; do
  n=drive_${cell%:*}_run${cell#*:}
  MODE=loc CHECK_ARGS=--strafe timeout --signal=INT --kill-after=60 1500 scripts/sim_drive_check.sh ${cell%:*} asset_anymal nav_empty \
    $R/$n.json allow_experimental_assets:=true legged_policy:=$T/anymal_r4/policy > $R/$n.txt 2>&1 9>&- < /dev/null
  note $n $?
  cp $R/$n.json $E/ 2>/dev/null
done
python3 $E/judge.py > $E/judgement.txt; echo "rules exit $?"
echo ALLDONE
