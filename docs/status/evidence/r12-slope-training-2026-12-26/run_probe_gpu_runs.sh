#!/bin/bash
# Body height, noise and left/right symmetry of the two policies trained on the GPU (A1 r3, Go2 r1) and the
# symmetry of the deployed B2 policy. Then drives Go2 r1 on the hill missions if it does not crouch.
# The rule is in README.md under "Go2 r1". Holds the physics lock.
cd /workspace/molar/ros_ws/bumperbot_ws
E=docs/status/evidence/r12-slope-training-2026-12-26
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export PYTHONPATH=$PWD/src/robot_lab_adapter:$PYTHONPATH OMP_NUM_THREADS=1
T=/workspace/molar/robot_lab_runtime/training
P=$PWD/install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
for run in a1:a1_slopes_r3:r3 go2:go2_slopes_r1:r1; do
  IFS=: read -r robot folder name <<< "$run"
  python3 $E/body_height.py $E/body-height-$robot-$name.json $T/$folder/policy > $E/body-height-$robot-$name.log 2>&1; echo "$robot height exit $?"
  python3 $E/noise_tracking.py $E/$robot-$name-noise.json $T/$folder > $E/$robot-$name-noise.log 2>&1; echo "$robot noise exit $?"
done
python3 $E/mirror_reach.py $T/a1_slopes_r3/checkpoints/latest.pt $T/go2_slopes_r1/checkpoints/latest.pt \
  unitree_b2=$P/b2_robot_lab > $E/mirror-gpu-runs.log 2>&1; echo "mirror exit $?"
flock -u 9; exec 9>&-
python3 - $E/body-height-go2-r1.json <<'P' || { echo "Go2 r1 crouches: no hill missions"; exit 0; }
import json, sys
rows = [row for part in json.load(open(sys.argv[1])) for row in part['rows']]
assert len(rows) == 8
low = min(row[phase][1] if row[phase] else 0. for row in rows for phase in ('walking', 'stopped'))
print('lowest median body height', low); sys.exit(low < .85)
P
OUT=/workspace/molar/robot_lab_runtime/r12-hill-missions-20261226/go2_r1 exec $E/run_hill_missions.sh go2 $T/go2_slopes_r1/policy
