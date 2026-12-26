#!/bin/bash
# Camera calibration with stop-and-shoot views. usage: [STEP=3.7] [AVERAGE=8] OUT=<ssd dir> CELLS="simulator:repeat ..." run_calibration.sh
cd "$(dirname "$0")/../../../.." || exit 1
mkdir -p "$OUT"; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > "$OUT/revision.txt"
for c in $CELLS; do
  IFS=: read -r sim rep <<< "$c"
  name=${sim}_bumperbot_calibration_room_r${rep}
  CHECK_ARGS="--stop-and-shoot ${STEP:-3.7} --average ${AVERAGE:-8} --save-frames $OUT/frames_$name" timeout --signal=INT 2400 scripts/r7_2_calibration_room_check.sh "$sim" bumperbot "$OUT/$name.json" > "$OUT/$name.txt" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" >> "$OUT/progress.txt"
done
echo ALLDONE >> "$OUT/progress.txt"
