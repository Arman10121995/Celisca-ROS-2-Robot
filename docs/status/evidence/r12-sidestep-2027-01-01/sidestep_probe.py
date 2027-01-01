#!/usr/bin/env python3
"""How a walking policy answers short velocity commands in four directions, from standing, on a flat map.

sidestep_probe.py ROBOT SIMULATOR OUTPUT_DIR [--speeds 0.2 0.3 0.4]

Each command lasts 3 s of simulation and is followed by 2 s of standing.  Printed per command, from
/odom/ground_truth in the frame of the heading at its start: metres along and across the command after 1 s and at
the end, the heading change, and how far the robot went on after the command.  Source the workspace first.
"""
import argparse, importlib.util, json, math, os, signal, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
spec = importlib.util.spec_from_file_location('screen', ROOT / 'scripts/legged_motion_screen.py')
screen = importlib.util.module_from_spec(spec); spec.loader.exec_module(screen)
DIRECTIONS = (('forward', 0.), ('back', 180.), ('left', 90.), ('right', -90.))

parser = argparse.ArgumentParser()
parser.add_argument('robot'); parser.add_argument('simulator'); parser.add_argument('output', type=Path)
parser.add_argument('--speeds', type=float, nargs='+', default=[.2, .3, .4])
args = parser.parse_args(); args.output.mkdir(parents=True, exist_ok=True)
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

name = '%s_%s' % (args.robot, args.simulator)
launch = subprocess.Popen(
    ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'robot_model:=' + args.robot,
     'simulator:=' + args.simulator, 'mode:=slam', 'map_name:=nav_empty', 'gui:=false', 'start_rviz:=false'],
    stdout=open(args.output / (name + '.launch.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init(); node = rclpy.create_node('sidestep_probe'); truth = []; rows = []; error = None
node.create_subscription(Odometry, '/odom/ground_truth', lambda m: truth.append((
    m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
    m.pose.pose.position.z, *screen.euler(m.pose.pose.orientation))), 50)
cmd = node.create_publisher(Twist, '/cmd_vel', 10)


def drive(vx, vy, seconds):
    began = truth[-1][0]; wall = time.monotonic()
    while truth[-1][0] - began < seconds:
        twist = Twist(); twist.linear.x, twist.linear.y = vx, vy
        cmd.publish(twist); rclpy.spin_once(node, timeout_sec=.02)
        if launch.poll() is not None or time.monotonic() - wall > 120.:
            raise RuntimeError('simulation stopped')
    return [s for s in truth if s[0] >= began]


try:
    deadline = time.monotonic() + 600.
    while True:                                              # settled: 3 mm over 1 s of simulation, 5 s in
        rclpy.spin_once(node, timeout_sec=.05)
        if launch.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError('no settled ground truth')
        if len(truth) > 20 and truth[-1][0] - truth[0][0] > 5.:
            z = [s[3] for s in truth if s[0] >= truth[-1][0] - 1.]
            if max(z) - min(z) < .003:
                break
    drive(0., 0., 2.)
    for speed in args.speeds:
        for label, degrees in DIRECTIONS:
            a = math.radians(degrees); s = drive(speed * math.cos(a), speed * math.sin(a), 3.)
            rest = drive(0., 0., 2.)
            start = s[0]; c, n = math.cos(start[6] + a), math.sin(start[6] + a)
            move = lambda p: (c * (p[1] - start[1]) + n * (p[2] - start[2]), -n * (p[1] - start[1]) + c * (p[2] - start[2]))
            one = next(p for p in s if p[0] - start[0] >= 1.)
            row = dict(speed=speed, direction=label, along_1s=move(one)[0], along_3s=move(s[-1])[0],
                       across_3s=move(s[-1])[1], yaw_deg=math.degrees(math.remainder(s[-1][6] - start[6], 2 * math.pi)),
                       after_stop=math.hypot(rest[-1][1] - s[-1][1], rest[-1][2] - s[-1][2]),
                       max_tilt=max(max(abs(p[4]), abs(p[5])) for p in s + rest))
            rows.append({k: v if isinstance(v, str) else round(v, 3) for k, v in row.items()})
            print('%-22s %.1f m/s %-8s 1 s %+.3f m, 3 s %+.3f m (%3.0f%%), across %+.3f m, heading %+5.1f deg, after the stop %.3f m' % (
                name, speed, label, row['along_1s'], row['along_3s'], 100 * row['along_3s'] / (3 * speed),
                row['across_3s'], row['yaw_deg'], row['after_stop']), flush=True)
except Exception as exc:
    error = '%s: %s' % (type(exc).__name__, exc); print(name, error)
finally:
    node.destroy_node(); rclpy.shutdown()
    try:
        os.killpg(launch.pid, signal.SIGINT); launch.wait(timeout=40)
    except Exception:
        try:
            os.killpg(launch.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
(args.output / (name + '.json')).write_text(json.dumps(dict(robot=args.robot, simulator=args.simulator, error=error, rows=rows), indent=1))
raise SystemExit(1 if error else 0)
