#!/bin/bash
# Every variant of sector_probe.py once, one Gazebo server at a time.
E=docs/status/evidence/r103-lidar-sector-2027-01-02; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r103-lidar-sector-20270102; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=120
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
xacro src/robot_lab_robots/bumperbot/urdf/bumperbot.urdf.xacro is_ignition:=true > "$OUT/bumperbot.urdf" || exit 1
PYTHONDONTWRITEBYTECODE=1 timeout --signal=INT 2400 python3 $E/sector_probe.py "$OUT/bumperbot.urdf" "$OUT/run1" \
  > "$OUT/run1.txt" 2>&1 < /dev/null 9>&-
echo "exit=$? $(date -Is)" >> "$OUT/progress.txt"
