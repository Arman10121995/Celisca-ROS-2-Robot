#!/usr/bin/env python3
"""How old is the joint state behind each policy target when the target arrives? Listens to a running launch.

    launch_delay.py [SECONDS]

Per /legged_policy/joint_targets message: simulated time (/clock) on arrival minus the
stamp of the newest /joint_states before it, and the wall time between the two messages
(the clock may be published too rarely to show the first). Listening only.
"""
import sys, time
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

clock, stamp, used, heard, clocks = None, None, None, None, 0
ages, waits, gaps, repeated, last = [], [], [], 0, None


def seconds(t):
    return t.sec + t.nanosec * 1e-9


def on_clock(m):
    global clock, clocks
    clock, clocks = seconds(m.clock), clocks + 1


def on_joints(m):
    global stamp, heard
    stamp, heard = seconds(m.header.stamp), time.monotonic()


def on_targets(_):
    global used, repeated, last
    if clock is None or stamp is None:
        return
    ages.append(clock - stamp)
    waits.append(time.monotonic() - heard)
    repeated += stamp == used
    if last is not None:
        gaps.append(clock - last)
    used, last = stamp, clock


rclpy.init()
node = rclpy.create_node('launch_delay')
qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
node.create_subscription(Clock, '/clock', on_clock, qos)
node.create_subscription(JointState, '/joint_states', on_joints, qos)
node.create_subscription(Float64MultiArray, '/legged_policy/joint_targets', on_targets, qos)
end = time.monotonic() + (float(sys.argv[1]) if len(sys.argv) > 1 else 10.)
start, t0 = time.monotonic(), None
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
    if t0 is None and clock is not None:
        start, t0 = time.monotonic(), clock
if len(ages) < 10:
    sys.exit('only %d targets heard' % len(ages))
speed = (clock - t0) / (time.monotonic() - start)


def spread(values):
    return '%.1f / %.1f / %.1f' % tuple(np.percentile(np.array(values) * 1e3, [5, 50, 95]))


print('targets %d, real-time factor %.2f, clock messages per simulated second %.0f' % (len(ages), speed, clocks / (clock - t0)))
print('ms, percentiles 5 / 50 / 95:')
print('  clock minus state stamp when the targets arrive  %s' % spread(ages))
print('  wall time between joint state and targets        %s' % spread(waits))
print('  simulated time between targets                   %s' % spread(gaps))
print('targets from a joint state used before: %d' % repeated)
