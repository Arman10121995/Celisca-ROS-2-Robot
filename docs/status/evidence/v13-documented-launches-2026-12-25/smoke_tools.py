#!/usr/bin/env python3
"""Start every documented algorithm node, and load every documented Python tool.

- ``ros2 run <package> <name>`` for the packages in NODES: it runs for 6 s, appears in the
  ROS graph and stops on Ctrl-C.
- Other ``ros2 run`` / ``python3 -m`` / ``python3 <script>`` commands whose source uses argparse: ``--help`` exits 0,
  which loads the module and its imports. Shell scripts: ``bash -n``. Nothing else of these commands runs.

Usage: smoke_tools.py OUTPUT.json   (workspace sourced, ROS domain otherwise unused)
"""
import json
import os
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'scripts'))
import check_documented_commands as documented  # noqa: E402

NODES = ('robot_lab_algorithms', 'pointcloud_to_laserscan')      # packages whose executables are nodes


def node_check(package, name, watcher):
    process = subprocess.Popen(['ros2', 'run', package, name], stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True, start_new_session=True)
    import rclpy
    seen, end = set(), time.monotonic() + 6
    while time.monotonic() < end and process.poll() is None:
        rclpy.spin_once(watcher, timeout_sec=.1)
        seen |= {n for n in watcher.get_node_names() if n != watcher.get_name() and not n.startswith('_ros2cli')}
    died = process.poll()
    if died is None:
        os.killpg(process.pid, signal.SIGINT)
    try:
        output = process.communicate(timeout=15)[0]
        stopped = True
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        output, stopped = process.communicate()[0], False
    return dict(passed=died is None and stopped and bool(seen), nodes=sorted(seen), exited_early=died, stopped=stopped,
                output=output[-1500:])


def help_check(command, source_text, shell):
    if not shell and 'argparse' not in source_text:
        return dict(passed=None, output='no argparse: not run')
    # Without a display, a command that ignores --help cannot open a window.
    environment = {k: v for k, v in os.environ.items() if k not in ('DISPLAY', 'WAYLAND_DISPLAY')}
    process = subprocess.Popen(['bash', '-n', command[-1]] if shell else [*command, '--help'], cwd=ROOT, text=True,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True, env=environment)
    try:
        output, ended = process.communicate(timeout=60)[0], True
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        output, ended = process.communicate()[0] + ' [still running after 60 s]', False
    failed = process.returncode != 0 or not ended
    return dict(passed=not failed, output=output[-1500:] if failed else '')


def main():
    import rclpy
    rclpy.init()
    watcher, done = rclpy.create_node('smoke_tools'), {}
    for record in documented.run(ROOT)['commands']:
        if record['status'] != 'ok' or record['kind'] not in ('script', 'ros2 run', 'python3 -m'):
            continue
        tokens, where = documented.unwrap(shlex.split(record['command'])), '%s:%d' % (record['document'], record['line'])
        if record['kind'] == 'ros2 run':
            key = ('node' if tokens[2] in NODES else 'help', *tokens[:4])
        elif record['kind'] == 'python3 -m':
            key = ('help', *tokens[:3])
        else:
            script = next((t for t in tokens if t.endswith(('.py', '.sh')) and (ROOT / t).is_file()), None)
            if script is None:
                done[(record['command'],)] = dict(passed=None, output='no script path found', documents=[where])
                continue
            key = ('help', 'python3', script) if script.endswith('.py') else ('shell', script)
        if key in done:
            done[key]['documents'].append(where)
            continue
        if key[0] == 'node':
            result = node_check(*key[3:], watcher)
        elif key[0] == 'shell':
            result = help_check(key[1:], '', True)
        else:
            text = (ROOT / key[2]).read_text() if key[1] == 'python3' and key[2] != '-m' else 'argparse'
            result = help_check(list(key[1:]), text, False)
        done[key] = dict(result, documents=[where])
        print({True: 'ok  ', False: 'FAIL', None: 'skip'}[result['passed']], ' '.join(key), flush=True)
    report = dict(schema='robot_lab.tool_smoke.v1', **documented.revision(ROOT),
                  commands=[dict(command=' '.join(k), **v) for k, v in done.items()])
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1) + '\n')
    results = [v['passed'] for v in done.values()]
    print('passed %d, failed %d, not run %d' % (results.count(True), results.count(False), results.count(None)))
    return 1 if False in results else 0


if __name__ == '__main__':
    sys.exit(main())
