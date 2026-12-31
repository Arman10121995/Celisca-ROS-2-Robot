#!/usr/bin/env python3
"""Save live cleaning progress separately from the final mission receipt."""

import argparse
import json
from pathlib import Path
import time


def write_progress(path, status, sim_s):
    # A timeout can leave this file behind. Do not copy any completion flags.
    fields = ('robot_model', 'state', 'stamp', 'task', 'tasks_left', 'coverage_pct',
              'distance_m', 'area_m2', 'remaining_s', 'battery_pct', 'pose', 'error')
    snapshot = {k: status[k] for k in fields if k in status}
    snapshot.update(partial=True, sim_s=sim_s, job_id=(status.get('job') or {}).get('id'))
    pending = path.with_suffix(path.suffix + '.tmp')
    pending.write_text(json.dumps(snapshot, indent=2, allow_nan=False) + '\n')
    pending.replace(path)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('robot')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('vacuum_progress_recorder')
    sim_s = None
    next_write = 0.

    def clock(message):
        nonlocal sim_s
        sim_s = message.clock.sec + message.clock.nanosec * 1e-9

    def status(message):
        nonlocal next_write
        now = time.monotonic()
        if now < next_write:
            return
        try:
            row = json.loads(message.data)
            if row.get('robot_model') == args.robot and row.get('job'):
                write_progress(args.output, row, sim_s)
                next_write = now + 5.
        except (ValueError, AttributeError, OSError) as exc:
            node.get_logger().warning(str(exc))

    node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
    node.create_subscription(String, '/vacuum/status', status, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
