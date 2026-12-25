#!/usr/bin/env python3
"""Run the scan and cloud perception nodes on one simulated Bumperbot and check that each keeps publishing.

Every node must publish a non-empty result at least three times in 60 s and still be alive at the end.
MuJoCo and PyBullet publish a depth image but no cloud: there, depth_image_to_pointcloud fills /oakd/points.
Usage: perception_live.py OUTPUT.json [simulator]   (workspace sourced, ROS domain otherwise unused)
"""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray

NODES = {'obstacle_detector': ('/perception/obstacles', MarkerArray),
         'scan_clusterer': ('/perception/clusters', MarkerArray),
         'euclidean_clusterer': ('/perception/euclidean_clusters', MarkerArray),
         'dbscan_clusterer': ('/perception/dbscan_clusters', MarkerArray),
         'pointcloud_segmenter': ('/perception/ground', PointCloud2),
         'ransac_ground_removal': ('/perception/ransac_ground', PointCloud2)}


def start(*command):
    return subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)


def stop(process):
    code = process.poll()
    if code is None:
        os.killpg(process.pid, signal.SIGINT)
    try:
        return code, process.communicate(timeout=40)[0]
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        return code, process.communicate()[0]


def main():
    simulator = sys.argv[2] if len(sys.argv) > 2 else 'gazebo'
    rclpy.init()
    node, inputs, results = rclpy.create_node('perception_live'), {}, {}
    log = open(Path(sys.argv[1]).with_suffix('.launch.log'), 'w')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'mode:=display', 'simulator:=' + simulator,
         'robot_model:=bumperbot', 'map_name:=nav_obstacle', 'gui:=false', 'start_rviz:=false'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    converter = None
    if simulator != 'gazebo':
        converter = subprocess.Popen(['ros2', 'run', 'robot_lab_algorithms', 'depth_image_to_pointcloud', '--ros-args', '-p',
                                      'output_topic:=/oakd/points', '-p', 'use_sim_time:=true'],
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        subscription = node.create_subscription(PointCloud2, '/oakd/points', lambda m: inputs.setdefault(
            'cloud', [m.width * m.height, m.header.frame_id]), qos_profile_sensor_data)
        end = time.monotonic() + 120
        while 'cloud' not in inputs and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.2)
        node.destroy_subscription(subscription)
        for name, (topic, kind) in NODES.items():
            sizes = []
            subscription = node.create_subscription(kind, topic, lambda m, sizes=sizes: sizes.append(
                len(m.markers) if hasattr(m, 'markers') else m.width * m.height), 10)
            process = start('ros2', 'run', 'robot_lab_algorithms', name, '--ros-args', '-p', 'use_sim_time:=true')
            began = time.monotonic()
            while (time.monotonic() - began < 60 and process.poll() is None
                   and (sum(size > 0 for size in sizes) < 3 or time.monotonic() - began < 10)):
                rclpy.spin_once(node, timeout_sec=.1)
            wall = time.monotonic() - began
            code, output = stop(process)
            node.destroy_subscription(subscription)
            results[name] = dict(passed=code is None and sum(size > 0 for size in sizes) >= 3, exited_early=code,
                                 messages=len(sizes), largest=max(sizes, default=0), wall_s=round(wall, 1),
                                 output=output[-600:])
            print(name, {k: v for k, v in results[name].items() if k != 'output'}, flush=True)
    finally:
        if converter:
            os.killpg(converter.pid, signal.SIGINT)
            converter.wait(timeout=20)
        os.killpg(launch.pid, signal.SIGINT)
        launch.wait(timeout=60)
    Path(sys.argv[1]).write_text(json.dumps(dict(simulator=simulator, inputs=inputs, nodes=results), indent=1) + '\n')
    return 0 if all(r['passed'] for r in results.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
