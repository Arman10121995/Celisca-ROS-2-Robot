"""Replay leg odometry offline from a bag and compare it with truth.

usage: replay_leg_odom.py BAG URDF [module]   (module: a leg_odometry variant to import, default the installed one)
Reports, per drive segment (truth jumps > 1 m split segments): truth path, the recorded /leg_odometry and
/odometry/filtered paths, and the replayed estimator's path, both as world-integrated (its own x, y) and as the
EKF's planar integration of the base-frame twist with the yaw.
"""
import importlib
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState

bag, urdf = sys.argv[1], open(sys.argv[2]).read()
lo = importlib.import_module(sys.argv[3] if len(sys.argv) > 3 else 'robot_lab_algorithms.leg_odometry')
types = {'/joint_states': JointState, '/imu/out': Imu, '/leg_odometry': Odometry,
         '/odometry/filtered': Odometry, '/odom/ground_truth': Odometry}
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
msgs = []
while reader.has_next():
    topic, data, t = reader.read_next()
    if topic in types:
        msgs.append((topic, deserialize_message(data, types[topic])))


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec*1e-9


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


# Segment on simulator restarts: the stamp going backwards.
segments, current, last = [], [], -1
for topic, m in msgs:
    s = stamp(m)
    if topic == '/joint_states' and s < last-1.0:
        segments.append(current); current = []
    if topic == '/joint_states':
        last = s
    current.append((topic, m))
segments.append(current)
for k, seg in enumerate(segments):
    kin = lo.LegKinematics(urdf, base_link='base')
    odo = lo.LegOdometry(kin)
    imu = None
    truth, rec, ekf, rep, planar = [], [], [], [], []
    px = py = 0.0; lastt = None
    for topic, m in seg:
        if topic == '/imu/out':
            q = m.orientation
            imu = (lo.quaternion_matrix(q.x, q.y, q.z, q.w), (m.angular_velocity.x, m.angular_velocity.y,
                                                              m.angular_velocity.z))
        elif topic == '/joint_states' and imu is not None:
            s = stamp(m)
            orientation, angular = odo.update(s, dict(zip(m.name, m.position)), dict(zip(m.name, m.velocity)), *imu)
            yaw = math.atan2(orientation[1, 0], orientation[0, 0])
            if lastt is not None and s > lastt:
                dt = min(s-lastt, .2); v = odo.velocity
                px += (math.cos(yaw)*v[0]-math.sin(yaw)*v[1])*dt; py += (math.sin(yaw)*v[0]+math.cos(yaw)*v[1])*dt
            lastt = s
            rep.append((s, odo.x, odo.y)); planar.append((s, px, py))
        elif topic == '/odom/ground_truth':
            p = m.pose.pose.position; truth.append((stamp(m), p.x, p.y))
        elif topic == '/leg_odometry':
            p = m.pose.pose.position; rec.append((stamp(m), p.x, p.y))
        elif topic == '/odometry/filtered':
            p = m.pose.pose.position; ekf.append((stamp(m), p.x, p.y))
    if len(truth) < 10 or len(rep) < 10:
        continue
    T = np.array(truth)
    moved = np.hypot(T[:, 1]-T[0, 1], T[:, 2]-T[0, 2])
    if moved.max() < 1.0:
        continue

    def length(a):
        a = np.array(a); return float(np.hypot(*np.diff(a[:, 1:], axis=0).T).sum()) if len(a) > 1 else 0.

    def disp(a):
        a = np.array(a); return float(math.hypot(a[-1, 1]-a[0, 1], a[-1, 2]-a[0, 2])) if len(a) > 1 else 0.
    print('segment %d: %.0f s, truth path %.2f m (straight %.2f)' % (k, T[-1, 0]-T[0, 0], length(truth), disp(truth)))
    for name, a in (('recorded leg', rec), ('recorded ekf', ekf), ('replay world', rep), ('replay planar', planar)):
        if a:
            print('   %-14s path %.2f  straight %.2f  ratio %.3f' % (name, length(a), disp(a), disp(a)/max(disp(truth), 1e-6)))
