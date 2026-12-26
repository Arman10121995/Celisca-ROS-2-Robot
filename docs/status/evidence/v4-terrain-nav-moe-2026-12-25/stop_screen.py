#!/usr/bin/env python3
"""Does a legged policy robot stand after a stop? (V4)

Walks 2.5 s in each of twelve motions that Nav2 commands, then sends nothing for 6 s, and records how far the base
goes from the point of the stop: [forward, sideways] metres. "late_speed" is its speed over the last 2 s; a robot
that stands is below 0.02 m/s. Launch, settling and arguments are those of scripts/legged_motion_screen.py.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time


MOTIONS = ((.5, 0.), (.4, 0.), (.4, .4), (.4, -.4), (.4, .8), (.4, -.8), (0., .8), (0., -.8), (-.4, 0.), (.5, .3),
           (.4, .8), (.4, -.8))


def euler(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1., min(1., 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', required=True)
    parser.add_argument('--simulator', required=True)
    parser.add_argument('--map', default='nav_empty')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=600.)
    parser.add_argument('--launch-arg', action='append', default=[], help='extra launch argument, repeatable')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    command = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'robot_model:=' + args.robot,
               'simulator:=' + args.simulator, 'mode:=slam', 'map_name:=' + args.map, 'gui:=false',
               'start_rviz:=false', *args.launch_arg]
    report = dict(robot=args.robot, simulator=args.simulator, map=args.map, command=command, phases=[], passed=False)
    launch = subprocess.Popen(command, stdout=open(args.output / 'launch.log', 'w'), stderr=subprocess.STDOUT,
                              start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('stop_screen')
    truth = []
    node.create_subscription(Odometry, '/odom/ground_truth', lambda m: truth.append((
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
        m.pose.pose.position.z, *euler(m.pose.pose.orientation))), 50)
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:                   # settled: 3 mm over 1 s of simulation, 5 s in
            rclpy.spin_once(node, timeout_sec=.05)
            if launch.poll() is not None:
                raise RuntimeError('launch exited with %s' % launch.returncode)
            if len(truth) > 20 and truth[-1][0] - truth[0][0] > 5.:
                window = [s for s in truth if s[0] >= truth[-1][0] - 1.]
                if max(s[3] for s in window) - min(s[3] for s in window) < .003:
                    break
        else:
            raise TimeoutError('no settled ground truth')
        time.sleep(2.)
        for linear, angular in MOTIONS:
            for twist, seconds in (((linear, angular), 2.5), (None, 6.)):
                rclpy.spin_once(node, timeout_sec=.05)
                start = truth[-1]
                while truth[-1][0] - start[0] < seconds:      # simulated seconds
                    if twist:                                 # no command at all while stopped, as Nav2 leaves it
                        m = Twist()
                        m.linear.x, m.angular.z = twist
                        cmd.publish(m)
                    rclpy.spin_once(node, timeout_sec=.02)
                    if launch.poll() is not None:
                        raise RuntimeError('launch exited with %s' % launch.returncode)
            stop, heading = [s for s in truth if s[0] >= start[0]], start[6]
            row = dict(linear=linear, angular=angular, after_s={}, stop_xy=[round(v, 2) for v in start[1:3]])
            for t in (.5, 1., 2., 3., 4., 6.):
                s = min(stop, key=lambda v: abs(v[0] - start[0] - t))
                dx, dy = s[1] - start[1], s[2] - start[2]
                row['after_s'][str(t)] = [round(dx * math.cos(heading) + dy * math.sin(heading), 3),
                                          round(-dx * math.sin(heading) + dy * math.cos(heading), 3)]
            last = [s for s in stop if s[0] >= stop[-1][0] - 2.]
            row['late_speed'] = round(math.hypot(last[-1][1] - last[0][1], last[-1][2] - last[0][2])
                                      / (last[-1][0] - last[0][0]), 3)
            # Standing roll and pitch: about the slope under the robot.
            row['late_tilt_deg'] = [round(math.degrees(v), 1) for v in last[-1][4:6]]
            report['phases'].append(row)
        report['passed'] = all(r['late_speed'] < .02 for r in report['phases'])
    except Exception as exc:
        report['error'] = '%s: %s' % (type(exc).__name__, exc)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(launch.pid, signal.SIGINT)
            launch.wait(timeout=40)
        except Exception:
            try:
                os.killpg(launch.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    (args.output / 'report.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
