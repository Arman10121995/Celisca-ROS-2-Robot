#!/usr/bin/env python3
"""Walking and turning screen for a legged policy robot on one backend (V4).

Default commands: forward 0.3 m/s, turn 0.5 rad/s, arc 0.25 m/s at 0.3
rad/s (``--forward``/``--turn`` scale them). Launches the robot in ``mode:=slam`` (the policies walk in loc/slam modes) on
a flat map, waits until truth settles, then commands ``/cmd_vel`` through
phases: forward, stop, turn in place, stop, forward while turning, stop.
Each phase is judged against the command from ``/odom/ground_truth``:

- **forward:** distance along the start heading over the commanded distance,
  lateral drift and heading change;
- **turn:** yaw change over the commanded yaw and the drift of the base;
- **arc:** path length and yaw change against the command;
- **stop:** travel in the settle after each phase.

Passes when every motion phase reaches 0.7–1.3 of its command and the robot
stays upright (|roll|, |pitch| < 0.6 rad). One simulation at a time; source
the workspace first. Prints and writes one JSON report.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time



def phases(forward=.3, turn=.5):
    """forward, stop, turn, stop, arc (0.83 x forward at 0.6 x turn), stop."""
    return (('forward', forward, 0., 8.), ('stop', 0., 0., 3.), ('turn', 0., turn, 8.), ('stop', 0., 0., 3.),
            ('arc', round(forward * 5 / 6, 3), round(turn * .6, 3), 8.), ('stop', 0., 0., 3.))


RATIO = (.7, 1.3)
UPRIGHT_RAD = .6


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
    parser.add_argument('--mode', default='slam', help='launch mode; the Go2W walks in loc only')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=600.)
    parser.add_argument('--forward', type=float, default=.3, help='forward command, m/s (a robot floor may be higher)')
    parser.add_argument('--turn', type=float, default=.5, help='turn-in-place command, rad/s')
    parser.add_argument('launch_args', nargs='*', help='more launch arguments, e.g. legged_policy:=go2w_robot_lab')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    command = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'robot_model:=' + args.robot,
               'simulator:=' + args.simulator, 'mode:=' + args.mode, 'map_name:=' + args.map, 'gui:=false',
               'start_rviz:=false', *args.launch_args]
    report = dict(robot=args.robot, simulator=args.simulator, map=args.map, command=command, phases=[],
                  forward=args.forward, turn=args.turn, passed=False)
    launch = subprocess.Popen(command, stdout=open(args.output / 'launch.log', 'w'), stderr=subprocess.STDOUT,
                              start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('legged_motion_screen')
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
        for name, linear, angular, seconds in phases(args.forward, args.turn):
            rclpy.spin_once(node, timeout_sec=.05)
            start, began = truth[-1], truth[-1][0]
            while truth[-1][0] - began < seconds:             # simulated seconds
                twist = Twist()
                twist.linear.x, twist.angular.z = linear, angular
                cmd.publish(twist)
                rclpy.spin_once(node, timeout_sec=.02)
                if launch.poll() is not None:
                    raise RuntimeError('launch exited with %s' % launch.returncode)
            end = truth[-1]
            samples = [s for s in truth if began <= s[0] <= end[0]]
            heading = start[6]
            dx, dy = end[1] - start[1], end[2] - start[2]
            along = dx * math.cos(heading) + dy * math.sin(heading)
            lateral = -dx * math.sin(heading) + dy * math.cos(heading)
            yaw = sum(math.remainder(b[6] - a[6], 2 * math.pi) for a, b in zip(samples, samples[1:]))
            path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(samples, samples[1:]))
            row = dict(phase=name, linear=linear, angular=angular, sim_s=round(end[0] - began, 2),
                       along_m=round(along, 3), lateral_m=round(lateral, 3), travel_m=round(math.hypot(dx, dy), 3),
                       path_m=round(path, 3),
                       yaw_rad=round(yaw, 3), max_tilt_rad=round(max(max(abs(s[4]), abs(s[5])) for s in samples), 3))
            duration = end[0] - began
            if linear:
                row['distance_ratio'] = round(along / (linear * duration), 3) if name == 'forward' else \
                    round(path / (linear * duration), 3)
            if angular:
                row['yaw_ratio'] = round(yaw / (angular * duration), 3)
            report['phases'].append(row)
        ratios = [r[k] for r in report['phases'] for k in ('distance_ratio', 'yaw_ratio') if k in r]
        report['passed'] = bool(ratios and all(RATIO[0] <= v <= RATIO[1] for v in ratios)
                                and all(r['max_tilt_rad'] < UPRIGHT_RAD for r in report['phases']))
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
