#!/usr/bin/env python3
"""Drive a robot straight across a generated terrain on each simulator and compare contact (V9).

For every simulator and heading it launches the robot on the terrain's spawn
pad facing that heading, holds a constant forward ``/cmd_vel`` until ground
truth has covered ``--distance`` (or the time runs out), and records
``/odom/ground_truth`` and wheel odometry. Along the path it compares the body
with the generated (quantised) surface under it:

- **height:** body z minus the terrain height, relative to the same quantity
  settled on the flat spawn pad (lift-off or sinking shows as a deviation);
- **pitch and roll:** the body's nose-up and left-up angles against the
  terrain's grade along and across the heading, averaged over the wheelbase;
- **progress:** distance covered, mean speed, the drift off the commanded line
  and the heading change; a robot stuck on a slope shows as low progress;
- **slip:** wheel-odometry path length over the truth path length (when a
  wheel odometry topic publishes).

One simulation at a time; source the workspace first. Writes ``report.json``
in ``--output`` and prints one line per drive.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from terrain_support_probe import expected_height  # noqa: E402

# Gazebo starts its ros2_control controllers only with a navigation stack.
MODES = dict(gazebo='slam')
# Root this far above the surface; the launch clears legs below the root above the ground (spawn_ground_z).
SPAWN_ABOVE_GROUND = .1


def euler(q):
    """(roll, pitch, yaw) of a quaternion message."""
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1., min(1., 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def grade(height, x, y, yaw, half):
    """Terrain angles (along, across) the heading, from heights ``half`` metres either side."""
    c, s = math.cos(yaw), math.sin(yaw)
    along = math.atan2(height(x + half * c, y + half * s) - height(x - half * c, y - half * s), 2 * half)
    across = math.atan2(height(x - half * s, y + half * c) - height(x + half * s, y - half * c), 2 * half)
    return along, across


def summarize(truth, wheel, height, start_s, heading, distance, half, joints=()):
    """Contact and progress metrics of one drive (truth: (t, x, y, z, roll, pitch, yaw))."""
    settled = [s for s in truth if s[0] <= start_s]
    if not settled:
        return dict(error='no ground truth before the drive')
    base = settled[-1]
    offset = base[3] - height(base[1], base[2])
    drive = [s for s in truth if s[0] > start_s]
    if len(drive) < 10:
        return dict(error='too little ground truth during the drive (%d samples)' % len(drive))
    rows = []
    for t, x, y, z, roll, pitch, yaw in drive:
        along, across = grade(height, x, y, yaw, half)
        rows.append((t, x, y, z - height(x, y) - offset, -pitch, roll, along, across))
    rows = np.array(rows)
    xy = rows[:, 1:3]
    steps = np.hypot(*np.diff(np.vstack([base[1:3], xy]), axis=0).T)
    covered = float(np.hypot(*(xy[-1] - base[1:3])))
    line = np.array([math.cos(heading), math.sin(heading)])
    offset_xy = xy[-1] - np.array(base[1:3])
    moving = rows[np.concatenate([[False], steps[1:] > 1e-4])] if len(rows) > 1 else rows
    report = dict(
        covered_m=round(covered, 3), reached=covered >= .95 * distance, path_m=round(float(steps.sum()), 3),
        drive_sim_s=round(float(rows[-1, 0] - start_s), 2),
        mean_speed_mps=round(float(steps.sum() / max(1e-6, rows[-1, 0] - start_s)), 3),
        along_line_m=round(float(offset_xy @ line), 3),
        off_line_m=round(float(offset_xy @ np.array([-line[1], line[0]])), 3),
        heading_change_deg=round(math.degrees(math.remainder(drive[-1][6] - base[6], 2 * math.pi)), 2),
        start_offset_m=round(offset, 4),
        terrain_rise_m=round(float(height(*xy[-1]) - height(base[1], base[2])), 3),
        max_grade_deg=round(float(np.degrees(np.abs(rows[:, 6]).max())), 2),
        height_dev_rms_m=round(float(np.sqrt(np.mean(rows[:, 3] ** 2))), 4),
        height_dev_max_m=round(float(np.abs(rows[:, 3]).max()), 4),
        pitch_vs_grade_rms_deg=round(float(np.degrees(np.sqrt(np.mean((moving[:, 4] - moving[:, 6]) ** 2)))), 2),
        roll_vs_grade_rms_deg=round(float(np.degrees(np.sqrt(np.mean((moving[:, 5] - moving[:, 7]) ** 2)))), 2),
        max_pitch_deg=round(float(np.degrees(np.abs(rows[:, 4]).max())), 2),
        max_roll_deg=round(float(np.degrees(np.abs(rows[:, 5]).max())), 2),
        final_xy=[round(float(v), 3) for v in xy[-1]],
        # The profile along the drive, every ~0.5 m, for comparing backends.
        profile=[[round(float(v), 3) for v in r[[0, 1, 2, 3, 4, 6]]]
                 for r in rows[np.searchsorted(np.cumsum(steps), np.arange(0., steps.sum(), .5))
                               .clip(0, len(rows) - 1)]])
    spins = [j[1] for j in joints if j[0] > start_s]
    if spins:
        report['wheel_joint_speed_radps'] = round(float(np.mean(spins)), 3)
    wheel_drive = [w for w in wheel if w[0] > start_s]
    if len(wheel_drive) > 10 and report['path_m'] > .05:
        wheel_path = float(np.hypot(*np.diff(np.array([w[1:3] for w in wheel_drive]), axis=0).T).sum())
        report.update(wheel_path_m=round(wheel_path, 3), wheel_over_truth=round(wheel_path / report['path_m'], 3))
    return report


def drive(log_path, args, simulator, heading, spawn_z, height, timeout, map_name):
    """One launch: settle, drive, measure; always stops the launch."""
    command = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py',
               'robot_model:=' + args.robot, 'mode:=' + (args.mode or MODES.get(simulator, 'display')), 'gui:=false',
               'start_rviz:=false', 'simulator:=' + simulator, 'map_name:=' + map_name,
               'spawn_x:=%.4f' % args.x, 'spawn_y:=%.4f' % args.y, 'spawn_z:=%.4f' % spawn_z,
               'spawn_ground_z:=%.4f' % (spawn_z - SPAWN_ABOVE_GROUND),
               'spawn_yaw:=%.4f' % heading, *args.launch_arg]
    with open(log_path, 'w') as log:
        launch = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        truth, wheel, joints = [], [], []
        node = rclpy.create_node('terrain_drive_probe_%d' % os.getpid())

        def on_truth(m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            truth.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, *euler(q)))

        def on_wheel(m):
            p = m.pose.pose.position
            wheel.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y))

        def on_joints(m):
            speeds = [abs(v) for n, v in zip(m.name, m.velocity) if 'wheel' in n]
            if speeds and truth:
                joints.append((truth[-1][0], float(np.mean(speeds))))

        node.create_subscription(Odometry, '/odom/ground_truth', on_truth, qos_profile_sensor_data)
        node.create_subscription(Odometry, args.wheel_odom, on_wheel, qos_profile_sensor_data)
        node.create_subscription(JointState, '/joint_states', on_joints, qos_profile_sensor_data)
        cmd = node.create_publisher(Twist, args.cmd_topic, 10)
        deadline = time.monotonic() + timeout
        start_s = None
        try:
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
                if launch.poll() is not None:
                    raise RuntimeError('launch exited with %s' % launch.returncode)
                if start_s is None:
                    if len(truth) < 20 or truth[-1][0] - truth[0][0] < args.settle_sim_s:
                        continue
                    window = [s for s in truth if s[0] >= truth[-1][0] - 1.]
                    z = [s[3] for s in window]
                    if len(window) < 5 or max(z) - min(z) > .002:
                        continue
                    start_s, start = truth[-1][0], truth[-1]
                    print('  settled at %.2f s, driving' % start_s, flush=True)
                    continue
                now = truth[-1]
                covered = math.hypot(now[1] - start[1], now[2] - start[2])
                if covered >= args.distance or now[0] - start_s > args.distance / args.speed * 2.5:
                    break
                twist = Twist()
                twist.linear.x = args.speed
                cmd.publish(twist)
            else:
                if start_s is None:
                    raise TimeoutError('no settled ground truth within %.0f s (%d samples)' % (timeout, len(truth)))
            stop_until = time.monotonic() + 1.5
            while time.monotonic() < stop_until:
                cmd.publish(Twist())
                rclpy.spin_once(node, timeout_sec=.05)
        finally:
            node.destroy_node()
        return summarize(truth, wheel, height, start_s, heading, args.distance, args.half_wheelbase, joints)
    finally:
        try:
            os.killpg(launch.pid, signal.SIGINT)
            launch.wait(timeout=40)
        except Exception:
            try:
                os.killpg(launch.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(3.)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--terrain', required=True, help='terrain id under $ROBOT_LAB_RUNTIME_ROOT/terrain')
    parser.add_argument('--robot', default='bumperbot')
    parser.add_argument('--simulators', default='gazebo,mujoco,pybullet,isaac')
    parser.add_argument('--headings', default='0,90,180,270', help='degrees, one drive each')
    parser.add_argument('--x', type=float, default=None, help='start (default: the spawn pad)')
    parser.add_argument('--y', type=float, default=None)
    parser.add_argument('--distance', type=float, default=8.)
    parser.add_argument('--speed', type=float, default=.3)
    parser.add_argument('--half-wheelbase', type=float, default=.15,
                        help='half the contact span for the terrain grade (m)')
    parser.add_argument('--wheel-odom', default='/robot_lab_controller/odom')
    parser.add_argument('--mode', default=None,
                        help='launch mode for every backend (default: slam on Gazebo, else display; '
                             'legged policies walk in loc/slam)')
    parser.add_argument('--cmd-topic', default='/cmd_vel',
                        help='velocity command topic (lab_tracked takes manual drive on /key_vel)')
    parser.add_argument('--settle-sim-s', type=float, default=3.)
    parser.add_argument('--timeout', type=float, default=480.)
    parser.add_argument('--launch-arg', action='append', default=[], help='extra launch argument (repeat)')
    parser.add_argument('--flat', default=None, metavar='MAP',
                        help='baseline: the same drives on this flat map (height 0) instead of the terrain')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(WORKSPACE / 'src' / 'robot_lab_utils'))
    from robot_lab_utils.terrain_generator import build, terrain_root
    folder = terrain_root() / args.terrain
    manifest = json.loads((folder / 'manifest.json').read_text())
    _, _, heights = build(manifest['inputs'])
    args.x = manifest['inputs']['spawn_x'] if args.x is None else args.x
    args.y = manifest['inputs']['spawn_y'] if args.y is None else args.y

    def height(x, y):
        return 0. if args.flat else expected_height(manifest, heights, x, y)

    spawn_z = height(args.x, args.y) + SPAWN_ABOVE_GROUND
    map_name = args.flat or args.terrain
    args.output.mkdir(parents=True, exist_ok=True)
    report_path = args.output / 'report.json'
    report = json.loads(report_path.read_text()) if report_path.exists() else dict(drives={})
    report.update(terrain=args.terrain, manifest_files=manifest['files'], robot=args.robot,
                  start=[args.x, args.y], distance_m=args.distance, speed_mps=args.speed,
                  half_wheelbase_m=args.half_wheelbase, launch_args=args.launch_arg, cmd_topic=args.cmd_topic, mode=args.mode,
                  method='constant forward velocity command from the start facing each heading; '
                         '/odom/ground_truth against the generated surface')
    import rclpy
    rclpy.init()
    for simulator in args.simulators.split(','):
        for heading_deg in (float(h) for h in args.headings.split(',')):
            key = '%s%s/%g' % ('flat-' if args.flat else '', simulator, heading_deg)
            if report['drives'].get(key, {}).get('covered_m') is not None:
                continue           # resume a partly finished report
            print(key, flush=True)
            try:
                result = drive(args.output / ('%s.log' % key.replace('/', '-')), args, simulator,
                               math.radians(heading_deg), spawn_z, height, args.timeout, map_name)
            except Exception as exc:
                result = dict(error='%s: %s' % (type(exc).__name__, exc))
            report['drives'][key] = result
            print(key, {k: v for k, v in result.items() if k != 'profile'}, flush=True)
            report_path.write_text(json.dumps(report, indent=1) + '\n')
    rclpy.shutdown()
    return 0 if all('error' not in r for r in report['drives'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
