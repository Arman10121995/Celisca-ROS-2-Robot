#!/bin/bash
# V6 experiment: the parked TIAGo probe on Isaac with the runtime NOT authoring the source wheel losses (PhysX joint-axis
# static/dynamic friction 2 Nm and viscous friction on the wheel joints). The installed asset contract is unchanged;
# only a temporary runtime build skips the authoring. The source is restored at once and the install rebuilt at the end.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v6-isaac-tiago-fetch-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
F=src/robot_lab_isaac/python/robot_lab_isaac/isaac_runtime.py
flock -w 14400 "$LOCK" bash -c "cd $HERE && python3 - <<'PY'
p='$F'; s=open(p).read()
old=\"        if cfg.get('source_wheel_losses'):\n\"
assert s.count(old) == 1
open(p, 'w').write(s.replace(old, \"        if False and cfg.get('source_wheel_losses'):     # EXPERIMENT run_nolosses.sh\n\", 1))
PY
colcon build --packages-select robot_lab_isaac; git checkout -- $F" > "$RUN/build-nolosses.log" 2>&1
echo "build-nolosses exit=$?" >> "$DIR/progress-nolosses.txt"; source "$HERE/install/setup.bash"
for i in 1 2; do
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/nolosses-parked-$i-launch.log" \
    --warmup 40 --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" -- \
    python3 "$DIR/parked_base_probe.py" 120 > "$RUN/nolosses-parked-$i.json" 2> "$RUN/nolosses-parked-$i.err"
  echo "nolosses-parked-$i exit=$?" >> "$DIR/progress-nolosses.txt"; cp "$RUN/nolosses-parked-$i.json" "$DIR/"
done
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac" > "$RUN/build-nolosses-restore.log" 2>&1
echo "build-restore exit=$?" >> "$DIR/progress-nolosses.txt"; echo ALLDONE >> "$DIR/progress-nolosses.txt"
