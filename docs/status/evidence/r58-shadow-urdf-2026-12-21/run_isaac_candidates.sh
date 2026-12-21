#!/bin/bash
# Generate the Isaac candidates (offline IK, under the lock, in a scratch copy of ./design: design.py writes its URDF
# into the working directory) and run one Isaac cycle each, after the round.
DIR=$(cd "$(dirname "$0")" && pwd); HERE=/workspace/molar/ros_ws/bumperbot_ws
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
WORK=${WORK:-$(mktemp -d)}; cp "$DIR"/design/*.py "$WORK"/
until grep -q "round done" "$DIR/progress.txt" 2>/dev/null; do sleep 20; done
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock bash -c \
  "cd $WORK && PYTHONPATH=$WORK:$HERE/src/robot_lab_utils:\$PYTHONPATH python3 $DIR/isaac_design/candidates.py $DIR/isaac_design/candidates.jsonl > /dev/null 2>&1"
while read -r line; do
  tag=$(python3 -c 'import json,sys; print(json.loads(sys.argv[1])["tag"])' "$line")
  "$DIR/run_candidate.sh" isaac "isaac-$tag" "$line"
done < "$DIR/isaac_design/candidates.jsonl"
echo "isaac candidates done" >> "$DIR/progress.txt"
