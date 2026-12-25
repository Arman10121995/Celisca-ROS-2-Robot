#!/usr/bin/env python3
"""Start every documented `ros2 launch` command and check that it comes up and stops.

The commands come from ``check_documented_commands.py``. Each runs on its own, without windows (``gui:=false
start_rviz:=false`` where the launch file has those arguments), and passes when

- ``/clock`` advances by ``--sim-seconds`` within ``--timeout`` real seconds. The flight stacks run on PX4's own
  clock and publish no ``/clock``: there, vehicle odometry (for the swarm, from every vehicle) must arrive for as long;
- with ``mode:=nav``, Nav2 reports active in that time;
- no launched process died before Ctrl-C;
- the launch exits within 60 s of Ctrl-C and leaves no process behind 15 s later, which gives the launch's own
  reaper (``robot_lab_utils.partition_reaper``) its time (leftovers are recorded, then killed).

Commands with a placeholder value (``<dir>``, ``$RUN``, ``/path/...``) are listed as skipped unless ``--replace``
gives them a real one, and a command that several documents give runs once. A pass means the launch starts; it does
not mean that its mission works.
Source ``scripts/ssd_env.sh`` and the workspace first, and run nothing else on the ROS domain.
"""
import argparse
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import time
import uuid
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import yaml  # noqa: E402
import check_documented_commands as documented  # noqa: E402

MARK = 'ROBOT_LAB_SMOKE_ID'
SWARM_SESSION = 'src/robot_lab_bringup/config/aerial_swarm_demo.yaml'
REAPER_S = 15.
PLACEHOLDER = re.compile(r'[<>$]|\.\.\.|:=/path/')
DIED = re.compile(r'\[ERROR\] \[([^\]]+)\]: process has died \[pid \d+, exit code (-?\d+)')


def headless(tokens, arguments):
    """The command with its windows switched off, for the switches that its launch file has."""
    off = {name: name + ':=false' for name in ('gui', 'start_rviz', 'rviz') if name in arguments}
    return [token for token in tokens if token.split(':=')[0] not in off] + list(off.values())


def flight_topics(root, inner, tokens):
    """The odometry topics that show a PX4 session flying-ready; empty for every other launch."""
    if inner[3] == 'aerial_swarm.launch.py':
        session = yaml.safe_load((Path(root) / SWARM_SESSION).read_text())
        return ['/swarm/%s/px4/odometry' % item['id'] for item in session['members']]
    return ['/px4/odometry'] if 'mode:=flight' in tokens else []


def launches(root, replace=()):
    """One record per distinct documented launch command, with every place that gives it."""
    source, found = documented.Source(root), {}
    for record in documented.run(root)['commands']:
        tokens = shlex.split(record['command']) if record['kind'] != 'unparsed' else []
        inner = documented.unwrap(tokens)
        if inner[:2] != ['ros2', 'launch'] or len(inner) < 4:
            continue
        where = '%s:%d' % (record['document'], record['line'])
        if record['command'] in found:
            found[record['command']]['documents'].append(where)
            continue
        path = source.launch_files.get(inner[3])
        text = path.read_text(errors='replace') if path else ''
        arguments = set(re.findall(r"DeclareLaunchArgument\(\s*['\"](\w+)", text))
        run = headless(tokens, arguments)
        for old, new in replace:
            run = [token.replace(old, new) for token in run]
        found[record['command']] = dict(documents=[where], command=record['command'], run=run,
                                        nav='mode:=nav' in tokens,
                                        flight=flight_topics(root, inner, tokens),
                                        placeholder=bool(PLACEHOLDER.search(' '.join(run))))
    return list(found.values())


def marked(mark):
    """{pid: command line} of the live processes started with this mark in their environment."""
    found, needle = {}, ('%s=%s' % (MARK, mark)).encode()
    for entry in Path('/proc').iterdir():
        if entry.name.isdigit() and int(entry.name) != os.getpid():
            try:
                if needle in (entry / 'environ').read_bytes().split(b'\0'):
                    line = (entry / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace').strip()
                    if line:                                  # empty for a zombie
                        found[int(entry.name)] = line
            except OSError:
                pass
    return found


def smoke(node, record, log, options):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from std_srvs.srv import Trigger
    mark, problems = uuid.uuid4().hex, []
    seen = {topic: [] for topic in record['flight'] or ['/clock']}      # simulated or arrival time in a flight
    if record['flight']:
        subscriptions = [node.create_subscription(
            Odometry, topic, lambda _, times=times: times.append(time.monotonic()), qos_profile_sensor_data)
            for topic, times in seen.items()]
    else:
        subscriptions = [node.create_subscription(
            Clock, '/clock', lambda m: seen['/clock'].append(m.clock.sec + m.clock.nanosec * 1e-9),
            qos_profile_sensor_data)]

    def spans():
        return {topic: times[-1] - times[0] if times else 0. for topic, times in seen.items()}
    client = node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
    active, future = not record['nav'], None
    began = time.monotonic()
    with open(log, 'w') as stream:
        launch = subprocess.Popen(['env', *record['run']], stdout=stream, stderr=subprocess.STDOUT,
                                  start_new_session=True, env={**os.environ, MARK: mark})
        while time.monotonic() - began < options.timeout and launch.poll() is None:
            rclpy.spin_once(node, timeout_sec=.1)
            if not active:
                if future is None and client.service_is_ready():
                    future = client.call_async(Trigger.Request())
                elif future is not None and future.done():
                    active, future = bool(future.result() and future.result().success), None
            if active and min(spans().values()) >= options.sim_seconds:
                break
        up = time.monotonic() - began
        if launch.poll() is not None:
            problems.append('launch exited with %s by itself' % launch.returncode)
        advanced = spans()
        problems += ['%s advanced only %.1f s' % (topic, span) if seen[topic] else 'no ' + topic
                     for topic, span in advanced.items() if span < options.sim_seconds]
        if not active:
            problems.append('Nav2 not active')
        text = Path(log).read_text(errors='replace')
        problems += ['%s died with exit code %s' % item for item in DIED.findall(text)]
        stopping = time.monotonic()
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
        try:
            launch.wait(timeout=60)
        except subprocess.TimeoutExpired:
            problems.append('launch still running 60 s after Ctrl-C')
        stop = time.monotonic() - stopping
        stopping = time.monotonic()
        while marked(mark) and time.monotonic() - stopping < REAPER_S:
            time.sleep(.5)
        reaped = time.monotonic() - stopping
        left = marked(mark)
        if left:
            problems.append('%d processes left after Ctrl-C' % len(left))
        for number in (signal.SIGTERM, signal.SIGKILL):
            for pid in marked(mark):
                try:
                    os.kill(pid, number)
                except ProcessLookupError:
                    pass
            time.sleep(3. if left else 0.)
    for subscription in subscriptions:
        node.destroy_subscription(subscription)
    node.destroy_client(client)
    return dict(passed=not problems, problems=problems, ready_wall_s=round(up, 1), stop_wall_s=round(stop, 1),
                reaped_wall_s=round(reaped, 1), advanced_s={topic: round(span, 1) for topic, span in advanced.items()},
                left=[line[:200] for line in left.values()])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--output', type=Path, help='folder for report.json and the launch logs')
    parser.add_argument('--only', default='', help='regular expression that the command must match')
    parser.add_argument('--replace', action='append', default=[], metavar='OLD=NEW',
                        help='value for a placeholder, for example /path/scenario.yaml=/data/faults.yaml')
    parser.add_argument('--timeout', type=float, default=240.)
    parser.add_argument('--sim-seconds', type=float, default=10.)
    parser.add_argument('--list', action='store_true', help='print the commands and run nothing')
    options = parser.parse_args(argv)
    root = Path(__file__).resolve().parents[1]
    replace = [item.split('=', 1) for item in options.replace]
    records = [r for r in launches(root, replace) if re.search(options.only, r['command'])]
    if options.list:
        for record in records:
            print('%s | %s' % ('skip' if record['placeholder'] else 'run ', shlex.join(record['run'])))
        return 0
    if not options.output:
        parser.error('--output is required')
    options.output.mkdir(parents=True, exist_ok=True)
    import rclpy
    rclpy.init()
    node = rclpy.create_node('smoke_documented_launches')
    report = dict(schema='robot_lab.launch_smoke.v1', **documented.revision(root), timeout_s=options.timeout,
                  sim_seconds=options.sim_seconds, launches=records)
    for index, record in enumerate(records):
        if record['placeholder']:
            record.update(passed=None, problems=['skipped: placeholder value'])
        else:
            record.update(smoke(node, record, options.output / ('%02d.log' % index), options), log='%02d.log' % index)
        outcome = {True: 'ok  ', False: 'FAIL', None: 'skip'}[record['passed']]
        print('%02d %s %s | %s' % (index, outcome, record['command'], '; '.join(record['problems'])), flush=True)
        (options.output / 'report.json').write_text(json.dumps(report, indent=1) + '\n')
    node.destroy_node()
    rclpy.shutdown()
    results = [record['passed'] for record in records]
    print('passed %d, failed %d, skipped %d' % (results.count(True), results.count(False), results.count(None)))
    return 1 if False in results else 0


if __name__ == '__main__':
    sys.exit(main())
