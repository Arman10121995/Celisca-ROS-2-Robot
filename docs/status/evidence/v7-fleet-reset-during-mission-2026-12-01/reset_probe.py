#!/usr/bin/env python3
"""V7/V11: reset a running Nav2 or fleet workload through the concurrent coordinator and judge it by truth.

One job per call: the coordinator launches the plant and the built-in Nav2
workload; 20 s after the workload starts, ConcurrentRunner.reset() stops it and
calls /robot_lab/reset. A truth listener on the job's ROS domain records the
spawn pose, the pose at the reset and the poses after the response until the
coordinator ends the job (at most 15 s).
"""
import argparse
import json
import math
import os
import threading
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

from robot_lab_benchmark.concurrent_runner import ConcurrentRunner, RunSpec

WORKLOAD_RUN_S = float(os.environ.get('RESET_AFTER_S', '20'))
WATCH_AFTER_S = 15.


def truth_listener(domain, samples, stop):
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('v11_reset_truth', context=context)

    def on_odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        samples.append((time.monotonic(), p.x, p.y, yaw))
    node.create_subscription(Odometry, '/odom/ground_truth', on_odom, qos_profile_sensor_data)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    while not stop.is_set():
        executor.spin_once(timeout_sec=.1)
    node.destroy_node()
    rclpy.shutdown(context=context)


def pose_at(samples, when):
    before = [s for s in samples if s[0] <= when]
    return before[-1] if before else None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--spec', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--report', required=True, type=Path)
    options = parser.parse_args()
    spec = RunSpec(**json.loads(options.spec.read_text())[0])
    events, started = [], threading.Event()
    state = {}

    def notify(result):
        events.append(dict(t=time.monotonic(), state=result.get('state'), id=result.get('id')))
        state.update(id=result.get('id'), domain=result.get('ros_domain_id'))
        if result.get('executed_task_command') and 'workload_started' not in state:
            state['workload_started'] = time.monotonic()
            started.set()

    runner = ConcurrentRunner(options.output, 1, notify)
    results = []
    thread = threading.Thread(target=lambda: results.extend(runner.run([spec])))
    thread.start()
    samples, stop = [], threading.Event()
    listener = None
    report = dict(spec=str(options.spec), workload_run_s=WORKLOAD_RUN_S, watch_after_s=WATCH_AFTER_S)
    while thread.is_alive() and state.get('domain') is None:
        time.sleep(.1)
    if state.get('domain') is not None:
        listener = threading.Thread(target=truth_listener, args=(state['domain'], samples, stop))
        listener.start()
    while not started.wait(1.):
        if not thread.is_alive():
            break
    if started.is_set():
        time.sleep(WORKLOAD_RUN_S)
        report['reset_requested_monotonic'] = time.monotonic()
        try:
            report['reset_response'] = runner.reset(state['id'])
        except Exception as exc:
            report['reset_error'] = str(exc)
        report['reset_returned_monotonic'] = time.monotonic()
        # The coordinator ends the job once the reset has stopped its
        # workload; truth is watched until the plant is gone.
        thread.join(timeout=WATCH_AFTER_S)
        report['job_ended_after_reset_s'] = (None if thread.is_alive() else
                                             round(time.monotonic() - report['reset_returned_monotonic'], 2))
    stop.set()
    thread.join(timeout=120)
    if listener:
        listener.join(timeout=10)
    spawn = samples[0] if samples else None
    at_start = pose_at(samples, state.get('workload_started', 0))
    at_reset = pose_at(samples, report.get('reset_requested_monotonic', 0))
    after = [s for s in samples if s[0] >= report.get('reset_returned_monotonic', math.inf)]

    def from_spawn(sample):
        return None if sample is None or spawn is None else round(math.dist(sample[1:3], spawn[1:3]), 4)
    report.update(
        truth_samples=len(samples),
        spawn_truth=spawn and [round(v, 4) for v in spawn[1:]],
        workload_start_from_spawn_m=from_spawn(at_start),
        reset_request_from_spawn_m=from_spawn(at_reset),
        after_reset_from_spawn_m=dict(
            first=from_spawn(after[0]) if after else None,
            final=from_spawn(after[-1]) if after else None,
            max=max((from_spawn(s) for s in after), default=None)),
        after_reset_yaw_change_rad=(round(abs(math.remainder(after[-1][3] - spawn[3], math.tau)), 4)
                                    if after and spawn else None),
        events=events,
        result=results[0] if results else None)
    options.report.write_text(json.dumps(report, indent=1, default=str))
    response = report.get('reset_response') or {}
    ack = 'success=True' in response.get('stdout', '') or bool((response.get('physical_reset') or {}).get('success'))
    print(json.dumps(dict(reset_rc=response.get('returncode'), ack=ack,
                          at_reset=report['reset_request_from_spawn_m'], after=report['after_reset_from_spawn_m'],
                          state=(report['result'] or {}).get('state'),
                          mission=(report['result'] or {}).get('mission_result'),
                          cleanup=(report['result'] or {}).get('cleanup_complete'))))


if __name__ == '__main__':
    main()
