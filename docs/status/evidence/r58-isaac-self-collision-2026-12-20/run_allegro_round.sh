#!/bin/bash
# Allegro round (2026-12-20): three bench cycles per backend, each closing the installed allegro_bench grasp for its
# simulator (grasp_stages), through cycle_candidate.py and the December 17 hand_cycle.py (stricter settled release).
DIR=$(cd "$(dirname "$0")" && pwd); HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=/workspace/molar/robot_lab_runtime/r58-isaac-self-collision-20261220
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
(cd "$HERE" && git rev-parse HEAD && git diff HEAD) > "$RUN/allegro-round-worktree.diff"
sha256sum "$(python3 -c 'import robot_lab_utils.allegro_bench as m; print(m.__file__)')" "$HERE/src/robot_lab_utils/robot_lab_utils/allegro_bench.py" > "$DIR/results/allegro-round-bench.sha256"
for sim in pybullet isaac; do
  for n in 1 2 3; do HAND=allegro "$DIR/run_cycle.sh" $sim allegro-$sim-$n --module allegro_bench --simulator $sim; done
done
