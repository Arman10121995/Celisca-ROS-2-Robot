#!/bin/bash
# The final round (2026-12-20): three bench cycles per backend, each closing the installed leap_bench grasp for its
# simulator (grasp_stages), through cycle_candidate.py and the unchanged December 17 hand_cycle.py.
DIR=$(cd "$(dirname "$0")" && pwd); HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=/workspace/molar/robot_lab_runtime/r58-isaac-self-collision-20261220
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
(cd "$HERE" && git rev-parse HEAD && git diff HEAD) > "$RUN/round-worktree.diff"
sha256sum "$(python3 -c 'import robot_lab_utils.leap_bench as m; print(m.__file__)')" "$HERE/src/robot_lab_utils/robot_lab_utils/leap_bench.py" > "$RUN/round-leap-bench.sha256"
for sim in isaac pybullet; do
  C=$(python3 -c "import json; from robot_lab_utils.leap_bench import GRASP_SECONDS, grasp_stages; print(json.dumps(dict(stages=grasp_stages('$sim'), seconds=GRASP_SECONDS)))")
  for n in 1 2 3; do "$DIR/run_cycle.sh" $sim final-$sim-$n "$C"; done
done
