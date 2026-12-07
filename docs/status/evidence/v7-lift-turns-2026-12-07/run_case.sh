#!/bin/bash
# V7: MOLAR and the Bumperbot bravo take the Open-RMF lift in turn (lift_turns.py): MOLAR up, then MOLAR down while
# bravo is sent up, then bravo down; fleet_facility on Gazebo. Usage: run_case.sh <name>; one lock hold per run.

HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r11-molar-rmf-2026-11-20
RUN=/workspace/molar/robot_lab_runtime/v7-lift-turns-20261207; OUT=$RUN/$1; mkdir -p "$OUT"
cd "$HERE"; source /opt/ros/humble/setup.bash; source install/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1
source scripts/rmf_env.sh; export ROS_DOMAIN_ID=117 IGN_PARTITION=lift_turns_$1 GZ_PARTITION=lift_turns_$1
python3 - "$OUT" <<'PY'
import os, signal, subprocess, sys, time
out = sys.argv[1]
here = '/workspace/molar/ros_ws/bumperbot_ws'
launch = subprocess.Popen(['ros2', 'launch', 'robot_lab_bringup', 'shared_world.launch.py',
    'session:=' + here + '/docs/status/evidence/v7-lift-turns-2026-12-07/session.yaml',
    'navigation:=true', 'rmf:=true', 'gui:=false', 'rviz:=false'], stdout=open(out + '/launch.log', 'w'),
    stderr=subprocess.STDOUT, start_new_session=True)
try:
    code = subprocess.call(['/usr/bin/python3', '-s', here + '/docs/status/evidence/v7-lift-turns-2026-12-07/lift_turns.py',
                            out, "900"], stdout=open(out + '/probe.log', 'w'), stderr=subprocess.STDOUT)
    print('probe exit', code)
finally:
    os.killpg(launch.pid, signal.SIGINT)
    for _ in range(60):
        if launch.poll() is not None: break
        time.sleep(1)
    else:
        os.killpg(launch.pid, signal.SIGKILL)
PY
