#!/usr/bin/env python3
"""V6: TIAGo base drive check on a running launch. /key_vel 0.1 m/s forward for 6 s, stop 3 s, then 0.3 rad/s in place for
6 s, stop 3 s; distance, heading turned and residual speed by /odom/ground_truth (2026-12-09). Prints JSON."""
import json, math, time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
rclpy.init(); node = rclpy.create_node('tiago_base_drive_probe')
truth = {}
def observe(m):
    q = m.pose.pose.orientation
    truth.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
                 v=math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y), w=m.twist.twist.angular.z)
node.create_subscription(Odometry, '/odom/ground_truth', observe, 10)
drive = node.create_publisher(Twist, '/key_vel', 10)
def spin(seconds, vx=0., wz=0.):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        t = Twist(); t.linear.x, t.angular.z = vx, wz; drive.publish(t)
        rclpy.spin_once(node, timeout_sec=.1)
start = time.monotonic()
while not truth and time.monotonic()-start < 60:
    rclpy.spin_once(node, timeout_sec=.1)
spin(3.)
a = dict(truth); spin(6., vx=.1); spin(3.); b = dict(truth)
spin(6., wz=.3); spin(3.); c = dict(truth)
turned = math.atan2(math.sin(c['yaw']-b['yaw']), math.cos(c['yaw']-b['yaw']))
print(json.dumps(dict(forward_m=round(math.hypot(b['x']-a['x'], b['y']-a['y']), 4), forward_heading_change_rad=round(b['yaw']-a['yaw'], 4),
                      turn_rad=round(turned, 4), turn_translation_m=round(math.hypot(c['x']-b['x'], c['y']-b['y']), 4),
                      residual_speed=round(c['v'], 4), residual_yaw_rate=round(c['w'], 4))))
