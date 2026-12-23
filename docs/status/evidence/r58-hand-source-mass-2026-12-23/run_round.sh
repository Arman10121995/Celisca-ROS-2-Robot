#!/bin/bash
# Three PyBullet cycles for each hand robot measured before with Bullet's phantom 1 kg links, then three Isaac cycles of
# the LEAP bench with the grasp both backends now share.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$DIR/results"
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
sha256sum $(python3 -c 'from robot_lab_utils import allegro_bench, hand_bench, leap_bench; print(allegro_bench.__file__, hand_bench.__file__, leap_bench.__file__)') > "$DIR/results/round-sources.sha256"
git -C "$HERE" rev-parse HEAD >> "$DIR/results/round-sources.sha256"
for r in leap_bench allegro_bench allegro_fer; do for n in 1 2 3; do bash "$DIR/run_case.sh" $r pybullet $r-$n; done; done
for n in 1 2 3; do WARMUP=60 bash "$DIR/run_case.sh" leap_bench isaac leap_bench-isaac-$n; done
echo "round ALLDONE" >> "$DIR/progress.txt"
