#!/usr/bin/env python3
"""Can Nav2's behaviours leave a footprint that overlaps a wall? (V4)

Bumperbot is spawned in MuJoCo nav_obstacle facing the south wall (surface
y = -8.50) at y = -8.375, 7 mm clear of it. The local costmap's footprint is
then enlarged to a 0.2 m radius (a dynamic parameter), so the footprint
overlaps the wall's laser cells by about 7 cm while the body is clear: the
Go2 case, a footprint larger than the clearance the robot really has. On the
running Nav2 stack the probe calls, in order:
1. /drive_on_heading forward 0.3 m (toward the wall);
2. /backup (Nav2 BackUp, 0.3 m away from the wall);
3. /drive_on_heading backward 0.3 m;
and records the truth pose (/odom/ground_truth) around each call. The
recorded runs (2026-12-03) called a robot_lab /escape behaviour in steps 1
and 3, which is DriveOnHeading whenever the start pose is free (README).

  ROS_DOMAIN_ID=117 python3 escape_probe.py <out.json> <launch.log>
"""
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from nav2_msgs.action import BackUp, DriveOnHeading
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

SPAWN_Y, SPAWN_YAW = -8.375, -math.pi / 2
FOOTPRINT_RADIUS_M = .2
LAUNCH = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'mode:=nav', 'simulator:=mujoco',
          'robot_model:=bumperbot', 'map_name:=nav_obstacle', 'gui:=false', 'start_rviz:=false',
          'spawn_x:=-7.0', 'spawn_y:=%s' % SPAWN_Y, 'spawn_yaw:=%s' % SPAWN_YAW]


def main():
    out, log = sys.argv[1], sys.argv[2]
    with open(log, 'w') as stream:
        launch = subprocess.Popen(LAUNCH, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('escape_probe')
    truth = {}
    node.create_subscription(Odometry, '/odom/ground_truth', lambda m: truth.update(
        y=m.pose.pose.position.y, x=m.pose.pose.position.x,
        yaw=2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)), 10)
    clients = dict(backup=ActionClient(node, BackUp, '/backup'),
                   drive=ActionClient(node, DriveOnHeading, '/drive_on_heading'))
    report = dict(spawn=dict(x=-7.0, y=SPAWN_Y, yaw=SPAWN_YAW), wall_surface_y=-8.5, calls=[])
    try:
        deadline = time.time() + 240
        while time.time() < deadline and not (truth and all(c.server_is_ready() for c in clients.values())):
            rclpy.spin_once(node, timeout_sec=.5)
        if not all(c.server_is_ready() for c in clients.values()):
            report['error'] = 'behavior servers not ready'
            return
        end = time.time() + 20          # let the local costmap fill
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=.2)
        report['footprint_radius_set'] = subprocess.run(
            ['ros2', 'param', 'set', '/local_costmap/local_costmap', 'robot_radius', str(FOOTPRINT_RADIUS_M)],
            capture_output=True, text=True, timeout=30).stdout.strip()
        end = time.time() + 3
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=.2)
        for name, distance, speed in (('drive', .3, .25), ('backup', .3, .15), ('drive', -.3, -.25)):
            goal = (BackUp if name == 'backup' else DriveOnHeading).Goal()
            goal.target.x, goal.speed, goal.time_allowance = distance, speed, Duration(sec=8)
            before = dict(truth)
            future = clients[name].send_goal_async(goal)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            handle = future.result()
            result = None
            if handle is not None and handle.accepted:
                done = handle.get_result_async()
                rclpy.spin_until_future_complete(node, done, timeout_sec=15)
                result = done.result()
            end = time.time() + 2
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=.1)
            after = dict(truth)
            report['calls'].append(dict(
                behavior=name, distance_m=distance, speed=speed,
                status=None if result is None else int(result.status),
                succeeded=result is not None and result.status == 4,
                truth_before=before, truth_after=after,
                moved_m=round(math.hypot(after['x'] - before['x'], after['y'] - before['y']), 4)))
            print(report['calls'][-1], flush=True)
    finally:
        with open(out, 'w') as stream:
            json.dump(report, stream, indent=1)
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=60)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)


if __name__ == '__main__':
    main()
