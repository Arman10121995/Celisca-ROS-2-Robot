#!/usr/bin/env python3
"""Measure /clock between the first and last motion command in a Nav2 mission bag.

Record with EXTRA_BAG_TOPICS="/cmd_vel /clock" scripts/sim_nav_mission.sh ...
Use the recorder's receipt timestamps, including the intervening cancellation,
stops and replanning. Mission success is scored separately by sim_nav_mission.
"""
import argparse
import json
import math
from pathlib import Path


def measure(samples):
    first = last = None
    clock = []
    count = 0
    previous = None
    for topic, receipt, message in samples:
        if previous is not None and receipt < previous:
            raise ValueError('Recorder timestamps are out of order')
        previous = receipt
        if topic == '/cmd_vel':
            velocity = (message.linear.x, message.linear.y, message.angular.z)
            if not all(map(math.isfinite, velocity)):
                raise ValueError('Invalid velocity command')
            if any(velocity):
                if first is None:
                    first = receipt
                last = receipt
                count += 1
        elif topic == '/clock':
            stamp = message.clock
            clock.append((receipt, stamp.sec * 10**9 + stamp.nanosec))
    if first is None or first == last:
        raise ValueError('No sustained motion command interval')
    interval = [(wall, sim) for wall, sim in clock if first <= wall <= last]
    if len(interval) < 2:
        raise ValueError('Missing /clock during commands')
    if any(b[1] < a[1] for a, b in zip(interval, interval[1:])):
        raise ValueError('Simulation clock reset during the mission')
    start, stop = interval[0], interval[-1]
    wall = (stop[0] - start[0]) / 1e9
    sim = (stop[1] - start[1]) / 1e9
    if wall <= 0 or sim <= 0:
        raise ValueError('Clock stalled during commands')
    return dict(commands=count, first_command_ns=first, last_command_ns=last,
                clock_messages=len(interval), first_clock_ns=start, last_clock_ns=stop,
                sim_s=sim, wall_s=wall, rtf=sim / wall,
                max_clock_gap_s=max(b[0]-a[0] for a, b in zip(interval, interval[1:])) / 1e9)


def read_bag(path):
    import rosbag2_py
    from geometry_msgs.msg import Twist
    from rclpy.serialization import deserialize_message
    from rosgraph_msgs.msg import Clock

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if types.get('/clock') != 'rosgraph_msgs/msg/Clock' or types.get('/cmd_vel') != 'geometry_msgs/msg/Twist':
        raise ValueError('Record /clock and /cmd_vel using EXTRA_BAG_TOPICS')
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/clock', '/cmd_vel']))
    while reader.has_next():
        topic, data, receipt = reader.read_next()
        yield topic, receipt, deserialize_message(data, Clock if topic == '/clock' else Twist)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    args = parser.parse_args()
    print(json.dumps(measure(read_bag(args.bag)), indent=2))
