"""Diagnose Isaac tracks: forward, turn, reverse on /key_vel; record belt state and truth."""
import json, math, os, signal, subprocess, sys, time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
out = sys.argv[1]
os.makedirs(out, exist_ok=True)
log = open(out + '/launch.log', 'w')
launch = subprocess.Popen(['ros2', 'launch', 'robot_lab_bringup', 'tracked_simulator.launch.py', 'simulator:=isaac',
                           'task:=display', 'gui:=false', 'rviz:=false', 'map_name:=nav_empty'],
                          stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init(); node = rclpy.create_node('belt_diag')
rows = []; truth = [None]; belt = [None]
def on_truth(m):
    p = m.pose.pose.position; q = m.pose.pose.orientation
    truth[0] = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)), m.twist.twist.angular.z)
node.create_subscription(Odometry, '/odom/ground_truth', on_truth, 10)
node.create_subscription(String, '/tracked/belt_state', lambda m: belt.__setitem__(0, json.loads(m.data)), 10)
pub = node.create_publisher(Twist, '/key_vel', 10)
try:
    end = time.monotonic() + 300
    while truth[0] is None or belt[0] is None:
        rclpy.spin_once(node, timeout_sec=.1)
        if time.monotonic() > end: raise SystemExit('no data')
    t0 = time.monotonic()
    while time.monotonic() - t0 < 8: rclpy.spin_once(node, timeout_sec=.05)
    for phase, v, w, dur in [('forward', .2, 0, 6), ('settle', 0, 0, 3), ('turn', 0, .4, 6), ('settle', 0, 0, 3), ('reverse', -.15, 0, 6), ('settle', 0, 0, 3)]:
        t0 = time.monotonic(); last = 0
        while time.monotonic() - t0 < dur:
            tw = Twist(); tw.linear.x = float(v); tw.angular.z = float(w)
            pub.publish(tw); rclpy.spin_once(node, timeout_sec=.05)
            if time.monotonic() - last > .25:
                last = time.monotonic(); rows.append(dict(phase=phase, truth=[round(x, 4) for x in truth[0]], belt=belt[0]))
finally:
    open(out + '/diag.jsonl', 'w').write('\n'.join(json.dumps(r) for r in rows) + '\n')
    node.destroy_node(); rclpy.shutdown()
    os.kill(launch.pid, signal.SIGINT)
    try: launch.wait(60)
    except Exception: os.killpg(launch.pid, signal.SIGKILL)
