#!/usr/bin/env python3
"""Record the gait navigation streams of a coordinator run on its own ROS domain (V7 snake diagnosis).

Waits for a `gait_simulator.launch.py ... task:=nav` launch, reads its
ROS_DOMAIN_ID from /proc, and records /gait/odometry, /gait/amcl_pose, /tf and
/odom/ground_truth there until that launch exits.

  python3 side_recorder.py <bag directory>
"""
import os
import signal
import subprocess
import sys
import time

TOPICS = ['/gait/odometry', '/gait/amcl_pose', '/tf', '/tf_static', '/odom/ground_truth', '/gait/odometry/state']


def find_launch():
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            cmd = open('/proc/%s/cmdline' % pid, 'rb').read().split(b'\0')
            if b'gait_simulator.launch.py' in b' '.join(cmd) and b'task:=nav' in cmd:
                env = dict(e.split(b'=', 1) for e in open('/proc/%s/environ' % pid, 'rb').read().split(b'\0') if b'=' in e)
                return int(pid), env.get(b'ROS_DOMAIN_ID', b'').decode()
        except OSError:
            continue
    return None, None


def main():
    out = sys.argv[1]
    pid = None
    while pid is None:
        pid, domain = find_launch()
        time.sleep(1)
    print('launch', pid, 'domain', domain, flush=True)
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-o', out] + TOPICS, env=dict(os.environ, ROS_DOMAIN_ID=domain),
                           start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    while os.path.exists('/proc/%d' % pid):
        time.sleep(1)
    os.killpg(bag.pid, signal.SIGINT)
    bag.wait(timeout=30)


if __name__ == '__main__':
    main()
