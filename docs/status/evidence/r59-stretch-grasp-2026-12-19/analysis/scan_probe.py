import json, sys, time, math, rclpy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('scan_probe'); got = {}
n.create_subscription(LaserScan, '/scan', lambda m: got.setdefault('scan', m), 10)
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: got.__setitem__('amcl', m), 10)
n.create_subscription(Odometry, '/odom/ground_truth', lambda m: got.__setitem__('truth', m), 10)
end = time.time() + 30
while time.time() < end and not ('scan' in got and 'truth' in got): rclpy.spin_once(n, timeout_sec=.2)
s = got['scan']
close = [(round(math.degrees(s.angle_min + i*s.angle_increment)), round(r, 3)) for i, r in enumerate(s.ranges) if math.isfinite(r) and r < .6]
a = got['amcl'].pose.pose.position if 'amcl' in got else None; t = got['truth'].pose.pose.position
json.dump(dict(n=len(s.ranges), range_min=s.range_min, frame=s.header.frame_id, close=close[:80], n_close=len(close),
               amcl=[a.x, a.y] if a else None, truth=[t.x, t.y], n_inf=sum(1 for r in s.ranges if not math.isfinite(r))), open(sys.argv[1], 'w'))
