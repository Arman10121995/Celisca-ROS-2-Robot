#!/bin/bash
# V2: the Isaac spawner reports a runtime that stops stepping. Launch Isaac display (Bumperbot, nav_obstacle), wait
# for readiness and steady stepping, freeze the Kit runtime with SIGSTOP for 40 s, resume it with SIGCONT, and keep the
# spawner's log and /robot_lab/health for the episode.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v2-isaac-stall-20261206; mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
export ROS_DOMAIN_ID=117
setsid ros2 launch robot_lab_bringup simulated_robot.launch.py mode:=display simulator:=isaac robot_model:=bumperbot \
  map_name:=nav_obstacle gui:=false start_rviz:=false > "$RUN/launch.log" 2>&1 &
LAUNCH=$!
for _ in $(seq 1 240); do grep -q "Isaac runtime ready" "$RUN/launch.log" && break; sleep 1; done
sleep 20
timeout 120 ros2 topic echo /robot_lab/health diagnostic_msgs/msg/DiagnosticArray --field status > "$RUN/health.txt" 2>&1 &
ECHO=$!
KIT=$(pgrep -f "isaac_runtime.py" | tr "\n" " ")
echo "kit pids $KIT stop $(date +%s)" > "$RUN/episode.txt"
kill -STOP $KIT; sleep 40; kill -CONT $KIT
echo "cont $(date +%s)" >> "$RUN/episode.txt"
sleep 15
kill -INT $ECHO 2>/dev/null; wait $ECHO 2>/dev/null
kill -INT -- -"$LAUNCH" 2>/dev/null
for _ in $(seq 1 40); do kill -0 "$LAUNCH" 2>/dev/null || break; sleep 1; done
kill -TERM -- -"$LAUNCH" 2>/dev/null; sleep 2; kill -KILL -- -"$LAUNCH" 2>/dev/null
grep -h "stalled\|stepping again\|Isaac runtime ready" "$RUN/launch.log" | sed 's/\[[0-9.]*\]//' > "$DIR/events.txt"
grep -o "message='[^']*'" "$RUN/health.txt" | uniq -c > "$DIR/health-summary.txt"
cp "$RUN/episode.txt" "$DIR/episode.txt"
echo ALLDONE >> "$DIR/progress.txt"
