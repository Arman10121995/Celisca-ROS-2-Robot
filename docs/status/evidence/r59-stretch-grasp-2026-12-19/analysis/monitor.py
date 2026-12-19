"""Log every articulation state (fingers, status) with the latest base twist, and every command, until killed."""
import json, sys, time, rclpy, signal
from std_msgs.msg import String
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('stretch_monitor'); out = open(sys.argv[1], 'w'); last = {}
def art(m):
    s = json.loads(m.data); ch = {c['name']: c for c in s.get('channels', [])}
    r, l = ch.get('joint_gripper_finger_right', {}), ch.get('joint_gripper_finger_left', {})
    out.write(json.dumps(dict(t=round(time.time(), 3), kind='state', status=s.get('status', '')[:90], holding=s.get('holding'),
        fr=[r.get('measured'), r.get('target'), r.get('reference')], fl=[l.get('measured'), l.get('target'), l.get('reference')],
        joints={k: round(c['measured'], 4) for k, c in ch.items() if c.get('measured') is not None}, base=last.get('base'))) + '\n')
def odom(m):
    t = m.twist.twist; last['base'] = [round(v, 4) for v in (t.linear.x, t.linear.y, t.angular.x, t.angular.y, t.angular.z)]
def cmd(m):
    out.write(json.dumps(dict(t=round(time.time(), 3), kind='command', data=json.loads(m.data).get('targets'))) + '\n')
n.create_subscription(String, '/molar/articulation/state', art, 50)
n.create_subscription(String, '/molar/articulation/command', cmd, 50)
n.create_subscription(Odometry, '/odom/ground_truth', odom, 10)
signal.signal(signal.SIGTERM, lambda *a: (out.close(), sys.exit(0)))
rclpy.spin(n)
