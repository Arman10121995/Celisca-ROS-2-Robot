#!/usr/bin/env python3
"""Fly a PX4 drone across a generated terrain and land on it (V9).

For every heading it launches Flight mode on the terrain (the drone's gear on
the spawn pad), runs the takeoff check and takes off, plans and executes a
route to a point ``--distance`` metres out at ``--altitude`` above the
terrain there, then lands on the hillside under that point. Recorded from
simulator truth (``/px4/odometry_truth``) against the generated surface:

- **clearance:** the lowest body height above the surface while in the air
  (the aerial planner treats the heightmap as solid ground);
- **arrival:** the distance of the hover from the goal;
- **landing:** whether PX4 confirmed the landing, the body height above the
  surface after it (against the same height on the flat pad), and the body's
  tilt against the grade of the landing site, which must stay under
  ``UPRIGHT_DEG`` (a flipped vehicle also reports landed).

The takeoff check gate is used as in Flight mode; nothing bypasses it. One
simulation at a time; source the workspace first. Writes ``report.json`` in
``--output``.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from terrain_support_probe import expected_height  # noqa: E402


# A landing counts only if the body ends within this of the slope under it (PX4 confirms a landing upside down).
UPRIGHT_DEG = 20.


def tilt_against(roll, pitch, yaw, height, x, y, half=.25):
    """Body roll and pitch minus the terrain grade across and along the body's heading (rad)."""
    c, s = math.cos(yaw), math.sin(yaw)
    along = math.atan2(height(x + half * c, y + half * s) - height(x - half * c, y - half * s), 2 * half)
    across = math.atan2(height(x - half * s, y + half * c) - height(x + half * s, y - half * c), 2 * half)
    return roll - across, -pitch - along, math.degrees(math.atan(math.hypot(math.tan(along), math.tan(across))))


def euler(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1., min(1., 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def stop_launch(launch, log_path):
    """Stop the launch group, then any flight runtime process of this run that outlived it."""
    try:
        # Only the launch process: it forwards one SIGINT to the flight runtime. Interrupting the
        # whole group as well interrupted the runtime's own landing/cleanup and left PX4 running.
        os.kill(launch.pid, signal.SIGINT)
        launch.wait(timeout=90)
    except Exception:
        try:
            os.killpg(launch.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    runs = set(re.findall(r'(ros-flight-\d{8}-\d{6}-[0-9a-f]+)', Path(log_path).read_text(errors='replace')))
    leftovers = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        try:
            cmdline = (proc / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if runs and any(run in cmdline for run in runs):
            leftovers.append(int(proc.name))
            try:
                os.kill(int(proc.name), signal.SIGKILL)
            except ProcessLookupError:
                pass
    time.sleep(3.)
    return leftovers


def fly(args, heading, height, log_path, truth=None):
    """One launch: takeoff check, takeoff, route to the goal, land; always stops the launch.

    ``args.launch_arguments`` (optional) is appended to the launch command; a
    list passed as ``truth`` receives every truth sample.
    """
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    yaw = math.radians(heading)
    targets = []
    for distance in ([args.via] if args.via else []) + [args.distance]:
        tx, ty = args.x + distance * math.cos(yaw), args.y + distance * math.sin(yaw)
        targets.append((tx, ty, height(tx, ty) + args.altitude))
    goal = targets[-1]
    result = dict(goal=[round(v, 3) for v in goal], phases=[], routes=[])
    if args.via:
        result['via'] = [round(v, 3) for v in targets[0]]
        # How far the straight segment from the via point to the goal would run below the surface.
        result['straight_intrusion_m'] = round(max(
            height(targets[0][0] + f * (goal[0] - targets[0][0]), targets[0][1] + f * (goal[1] - targets[0][1]))
            - (targets[0][2] + f * (goal[2] - targets[0][2])) for f in np.linspace(0., 1., 400)), 3)
    command = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'robot_model:=' + args.robot,
               'simulator:=' + args.simulator, 'mode:=flight', 'map_name:=' + args.terrain, 'gui:=false',
               'start_rviz:=false', *getattr(args, 'launch_arguments', ())]
    result['command'] = command
    with open(log_path, 'w') as log:
        launch = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    node = rclpy.create_node('terrain_flight_probe')
    status, planning, truth = {}, {}, [] if truth is None else truth
    started = time.monotonic()
    node.create_subscription(String, '/px4/status', lambda m: status.update(json.loads(m.data)), 10)
    node.create_subscription(String, '/px4/planning/status',
                             lambda m: (planning.clear(), planning.update(json.loads(m.data))), 10)

    def on_truth(m):
        p = m.pose.pose.position
        truth.append((time.monotonic() - started, p.x, p.y, p.z, *euler(m.pose.pose.orientation)))
    node.create_subscription(Odometry, '/px4/odometry_truth', on_truth, 10)
    goal_pub = node.create_publisher(PoseStamped, '/px4/plan_goal', 1)
    clients = {name: node.create_client(Trigger, '/px4/' + name)
               for name in ('takeoff_check', 'takeoff', 'plan_execute', 'hold', 'land')}

    def until(predicate, seconds, label):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if launch.poll() is not None:
                raise RuntimeError('launch exited with %s' % launch.returncode)
            if predicate():
                return round(time.monotonic() - started, 2)
        raise TimeoutError(label)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)

    def call(name):
        clients[name].wait_for_service(timeout_sec=30)
        future = clients[name].call_async(Trigger.Request())
        until(future.done, 30, name)
        answer = future.result()
        result['phases'].append(dict(call=name, success=answer.success, message=answer.message,
                                     t=round(time.monotonic() - started, 2)))
        return answer.success

    marks = {}
    try:
        until(lambda: status.get('position_ready') and status.get('phase') == 'idle', args.timeout, 'FCU ready')
        for takeoff_attempt in range(3):   # PX4 can deny arming on a transient sensor-health check under load
            for attempt in range(5):        # the landed estimate can still settle by > 5 cm during a check
                until(lambda: status.get('takeoff_ready'), 240, 'FCU takeoff-ready')
                if not call('takeoff_check'):
                    raise RuntimeError('takeoff check refused: %s' % result['phases'][-1]['message'])
                until(lambda: planning.get('takeoff', {}).get('state') in ('clear', 'failed', 'invalidated'), 120,
                      'takeoff check result')
                if planning['takeoff']['state'] != 'invalidated':
                    break
                spin(5.)
            if planning['takeoff']['state'] != 'clear':
                raise RuntimeError('takeoff check %s: %s' % (planning['takeoff']['state'],
                                                             planning['takeoff'].get('error')))
            marks['pad'] = truth[-1] if truth else None
            if not call('takeoff'):
                raise RuntimeError('takeoff refused')
            try:
                marks['airborne'] = until(lambda: status.get('phase') == 'flying', 120, 'airborne')
                break
            except TimeoutError:
                result['takeoff_retries'] = result.get('takeoff_retries', 0) + 1
                until(lambda: status.get('phase') == 'idle', 60, 'back to idle')
                spin(10.)
        else:
            raise RuntimeError('not airborne after three takeoff attempts')
        spin(3.)
        for target in targets:
            message = PoseStamped()
            message.header.frame_id = 'map'
            message.pose.position.x, message.pose.position.y, message.pose.position.z = target
            message.pose.orientation.w = 1.
            for attempt in range(5):        # stale plans (hover drift) and execute-time rechecks plan again
                request = (planning.get('goal_request') or 0) + 1
                goal_pub.publish(message)
                until(lambda: (planning.get('goal_request') or 0) >= request
                      and planning.get('state') in ('planned', 'failed', 'rejected'), 120, 'plan result')
                if planning['state'] != 'planned':
                    raise RuntimeError('plan %s: %s' % (planning['state'], planning.get('error')))
                if call('plan_execute'):
                    until(lambda: planning.get('state') in ('executing', 'rejected', 'route_stopped'), 60,
                          'execute recheck')
                    if planning['state'] != 'rejected':
                        break
                spin(3.)
            else:
                raise RuntimeError('execute refused: %s' % result['phases'][-1]['message'])
            result['routes'].append(planning.get('route') or planning.get('waypoints'))
            until(lambda: math.dist(status.get('position_enu') or (1e9, 0, 0), target) < .4, args.timeout,
                  'reached %s' % (target,))
            try:
                until(lambda: planning.get('state') != 'executing', 15, 'route end')
            except TimeoutError:
                call('hold')
                until(lambda: planning.get('state') != 'executing', 15, 'route end after Hold')
            spin(3.)
        marks['reached'] = round(time.monotonic() - started, 2)
        marks['hover'] = truth[-1] if truth else None
        marks['land'] = round(time.monotonic() - started, 2)
        if not call('land'):
            raise RuntimeError('land refused')
        marks['landed'] = until(lambda: status.get('phase') == 'idle' and status.get('landed_state') == 1, 180,
                                'landed')
        spin(5.)
    except Exception as exc:
        result['error'] = '%s: %s' % (type(exc).__name__, exc)
    finally:
        result['last_status'] = {k: status.get(k) for k in ('phase', 'landed_state', 'position_enu', 'armed')}
        result['last_planning_state'] = planning.get('state')
        node.destroy_node()
        result['leftover_pids'] = stop_launch(launch, log_path)
    return summarize(result, marks, truth, goal, height)


def summarize(result, marks, truth, goal, height):
    if not truth:
        result.setdefault('error', 'no truth samples')
        return result
    rows = np.array(truth)
    pad = marks.get('pad')
    if pad:
        result['pad_offset_m'] = round(pad[3] - height(pad[1], pad[2]), 4)
    if 'airborne' in marks and 'land' in marks:
        air = rows[(rows[:, 0] >= marks['airborne']) & (rows[:, 0] <= marks['land'])]
        above = np.array([z - height(x, y) for _, x, y, z, *_ in air])
        lowest = int(np.argmin(above))
        result['min_clearance_m'] = round(float(above[lowest]), 3)
        result['min_clearance_at'] = [round(float(v), 2) for v in air[lowest, 1:3]]
        result['path_m'] = round(float(np.hypot(*np.diff(air[:, 1:3], axis=0).T).sum()), 2)
        result['flight_s'] = round(marks['land'] - marks['airborne'], 1)
        result['max_z_m'] = round(float(air[:, 3].max()), 3)
    hover = marks.get('hover')
    if hover:
        result['hover_error_m'] = round(math.dist(hover[1:4], goal), 3)
    if 'landed' in marks:
        x, y, z, roll, pitch, yaw = truth[-1][1:]
        result['landed_xy'] = [round(x, 3), round(y, 3)]
        result['landed_offset_m'] = round(z - height(x, y), 4)
        r, p, site = tilt_against(roll, pitch, yaw, height, x, y)
        result['landing_grade_deg'] = round(site, 2)
        result['landed_roll_pitch_deg'] = [round(math.degrees(roll), 2), round(math.degrees(pitch), 2)]
        result['landed_tilt_vs_grade_deg'] = [round(math.degrees(r), 2), round(math.degrees(p), 2)]
    result['marks_s'] = {k: marks[k] for k in ('airborne', 'reached', 'land', 'landed') if k in marks}
    result['trace'] = [[round(float(v), 3) for v in row[:4]] for row in rows[::10]]
    result['upright'] = bool(result.get('landed_tilt_vs_grade_deg')
                             and max(abs(v) for v in result['landed_tilt_vs_grade_deg']) < UPRIGHT_DEG)
    result['passed'] = bool(not result.get('error') and 'landed' in marks and result.get('min_clearance_m', -1) > 0
                            and result['upright'])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--terrain', required=True, help='terrain id under $ROBOT_LAB_RUNTIME_ROOT/terrain')
    parser.add_argument('--robot', default='px4_x500', help='px4_x500 (Gazebo) or px4_iris (MuJoCo)')
    parser.add_argument('--simulator', default='gazebo')
    parser.add_argument('--headings', default='0,90,225,315', help='degrees, one flight each')
    parser.add_argument('--distance', type=float, default=8.)
    parser.add_argument('--altitude', type=float, default=1.5, help='goal height above the terrain there (m)')
    parser.add_argument('--via', type=float, default=0.,
                        help='first fly to this distance out at --altitude, then to the goal (a low approach '
                             'over whatever lies between)')
    parser.add_argument('--timeout', type=float, default=600.)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(WORKSPACE / 'src' / 'robot_lab_utils'))
    from robot_lab_utils.terrain_generator import build, terrain_root
    manifest = json.loads((terrain_root() / args.terrain / 'manifest.json').read_text())
    _, _, heights = build(manifest['inputs'])
    args.x, args.y = manifest['inputs']['spawn_x'], manifest['inputs']['spawn_y']

    def height(x, y):
        return expected_height(manifest, heights, x, y)

    args.output.mkdir(parents=True, exist_ok=True)
    report_path = args.output / 'report.json'
    report = json.loads(report_path.read_text()) if report_path.exists() else dict(flights={})
    report.update(terrain=args.terrain, manifest_files=manifest['files'], robot=args.robot,
                  simulator=args.simulator, start=[args.x, args.y], distance_m=args.distance,
                  altitude_m=args.altitude, via_m=args.via,
                  method='Flight mode: takeoff check, takeoff, planned route to the goal, land under it; '
                         '/px4/odometry_truth against the generated surface')
    import rclpy
    rclpy.init()
    try:
        for heading in [float(h) for h in args.headings.split(',')]:
            key = '%s/%d' % (args.simulator, heading)
            print('%s: flying' % key, flush=True)
            result = fly(args, heading, height, args.output / ('%s-%d.log' % (args.simulator, heading)))
            report['flights'][key] = result
            report_path.write_text(json.dumps(report, indent=1))
            print(key, {k: v for k, v in result.items() if k not in ('trace', 'phases', 'command', 'routes')},
                  flush=True)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
