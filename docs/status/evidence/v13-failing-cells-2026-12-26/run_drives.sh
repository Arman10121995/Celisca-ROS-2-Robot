#!/bin/bash
# Drive and command-loss screens. usage: OUT=<ssd dir> CELLS="simulator:robot:drive|loss ..." run_drives.sh
cd "$(dirname "$0")/../../../.." || exit 1
mkdir -p "$OUT"; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
source scripts/ssd_env.sh >/dev/null 2>&1
git rev-parse HEAD > "$OUT/revision.txt"
for c in $CELLS; do
  IFS=: read -r sim robot check <<< "$c"
  name=${sim}_${robot}_nav_empty_${check}
  args=; launch=; mode=display
  [ "$check" = loss ] && args=--command-loss
  case $sim in gazebo|isaac) mode=loc ;; esac   # Gazebo starts its controllers with localization
  case $robot in
    lab_tracked*) args="$args --cmd-topic /key_vel" ;;
    asset_hello_stretch3) args="$args --speed-scale 0.45"; launch=allow_experimental_assets:=true; [ "$sim" = gazebo ] || mode=display ;;
    asset_*) launch=allow_experimental_assets:=true ;;
  esac
  MODE=$mode CHECK_ARGS=$args TIMEOUT=600 timeout --signal=INT 1200 \
    scripts/sim_drive_check.sh "$sim" "$robot" nav_empty "$OUT/$name.json" $launch > "$OUT/$name.txt" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" >> "$OUT/progress.txt"
done
echo ALLDONE >> "$OUT/progress.txt"
