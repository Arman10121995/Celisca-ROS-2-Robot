#!/bin/bash
# Twenty walk starts with the earlier and twenty with the new start gains, in alternating blocks of five, then turns with
# the new ones. Holds the physics lock for the whole round.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/r53-bhl-start-sway-20270102
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117; cd "$HERE" || exit 1
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
SITE=install/robot_lab_adapter/lib/python3.10/site-packages/robot_lab_adapter
for module in bhl_balance bhl_policy humanoid_policy_controller; do
  cmp "src/robot_lab_adapter/robot_lab_adapter/$module.py" "$SITE/$module.py" \
    || { echo "robot_lab_adapter is not rebuilt" | tee "$RUN/progress.txt"; exit 2; }
done
git rev-parse HEAD > "$RUN/commit.txt"; : > "$RUN/progress.txt"
# The earlier gains: the installed package with the two changed modules as they were.
rm -rf "$RUN/before"; mkdir "$RUN/before"; cp -r "$SITE" "$RUN/before/"
for module in bhl_balance humanoid_policy_controller; do
  git show "8ca05d31:src/robot_lab_adapter/robot_lab_adapter/$module.py" > "$RUN/before/robot_lab_adapter/$module.py"
done
screen() { # NAME PYTHONPATH-PREFIX CASES...
  local name=$1 prefix=$2; shift 2
  env PYTHONPATH="$prefix$PYTHONPATH" python3 -c "import robot_lab_adapter.humanoid_policy_controller as m; print('$name', m.__file__)" \
    >> "$RUN/progress.txt" 9>&-
  env PYTHONPATH="$prefix$PYTHONPATH" timeout --signal=INT 2400 python3 scripts/bhl_policy_screen.py --out "$RUN/$name" "$@" \
    < /dev/null > "$RUN/$name.log" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" >> "$RUN/progress.txt"
  cp "$RUN/$name/summary.json" "$DIR/results/$name.json"
}
for block in 1 2 3 4; do
  starts=(); for i in 1 2 3 4 5; do starts+=(--case "walk$i=0.25,0"); done
  screen "before$block" "$RUN/before:" "${starts[@]}"
  screen "after$block" "" "${starts[@]}"
done
screen after-turns "" --case left1=0,0.3 --case right1=0,-0.3 --case left2=0,0.3 --case right2=0,-0.3 \
  --case left3=0,0.3 --case right3=0,-0.3
python3 "$DIR/judge.py" "$RUN" > "$DIR/results/judgement.txt"
echo "ALLDONE" >> "$RUN/progress.txt"
