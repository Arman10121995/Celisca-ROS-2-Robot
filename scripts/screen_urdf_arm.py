#!/usr/bin/env python3
"""Arm screen for a running robot on the URDF articulation contract
(robot_lab_utils.urdf_articulation: /molar/articulation/{state,command,heartbeat,stop}).

On an already running launch it:
1. moves each position joint by ``--delta`` rad (clamped to its limits) and
   back, recording settle time, steady error (it must stay within twice
   ``--tolerance`` for a second after reaching the target) and whether the base was inhibited
   while the joint moved. A move that does not settle (an arm at its zero
   pose stalls against the floor or its own body) is retried by ``-delta``,
   and the report says so;
2. turns each velocity channel (PR2's unranged rolls) at 0.3 rad/s or its
   lower limit, both ways, and back to zero: it must follow and then hold;
3. sends a long move and calls Stop part-way: the joint must hold;
4. sends a long move and withholds the heartbeat: the plant must hold.
A contract fault holds the plant until a reset and refuses every later command,
so the screen ends there as failed and names the fault.
Prints a JSON report; exit 0 when every check passed.
"""
import argparse
import json
import math
import sys
import time

import rclpy
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--delta', type=float, default=0.5)
    ap.add_argument('--tolerance', type=float, default=0.03, help='rad, settled error')
    ap.add_argument('--settle-timeout', type=float, default=20.0)
    ap.add_argument('--ready-timeout', type=float, default=300.0)
    ap.add_argument('--trace', action='store_true', help='record every joint and the reference during each move')
    ap.add_argument('--expect-model-sha256', help='Require this exact simulation model before commanding motion')
    ap.add_argument('--progress', help='Write the report so far to this file after every joint, '
                                       'so a run that is stopped from outside still says how far it came')
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('urdf_arm_screen')
    state = {}
    node.create_subscription(String, '/molar/articulation/state', lambda m: state.update(json.loads(m.data)), 10)
    command = node.create_publisher(String, '/molar/articulation/command', 10)
    heartbeat = node.create_publisher(Empty, '/molar/articulation/heartbeat', 10)
    stop = node.create_client(Trigger, '/molar/articulation/stop')
    beating = [True]
    last_beat = [0.0]

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            if args.expect_model_sha256 and state.get('initialized'):
                if (state.get('model_sha256') != args.expect_model_sha256
                        or state.get('plant_id') != report.get('plant_id', state.get('plant_id'))):
                    raise RuntimeError('Arm plant changed during screen')
            if beating[0] and time.monotonic() - last_beat[0] > 0.1:
                heartbeat.publish(Empty())
                last_beat[0] = time.monotonic()

    def channels():
        return {c['name']: c for c in state.get('channels', [])}

    def send(targets):
        command.publish(String(data=json.dumps({'plant_id': state['plant_id'], 'targets': targets})))

    report = {'phases': [], 'passed': False}

    def save_progress():
        if args.progress:
            with open(args.progress, 'w') as handle:
                json.dump(dict(report, passed=False), handle, indent=1)

    deadline = time.monotonic() + args.ready_timeout
    while not (state.get('initialized') and channels()) and time.monotonic() < deadline:
        spin(0.2)
    if not state.get('initialized'):
        report['error'] = 'no initialized articulation state'
        print(json.dumps(report, indent=1))
        return 1
    if args.expect_model_sha256:
        if state.get('model_sha256') != args.expect_model_sha256:
            print(json.dumps(dict(error='unexpected articulation model', passed=False)))
            return 1
        report.update(model_sha256=state['model_sha256'], plant_id=state['plant_id'])
    joints = [n for n, c in channels().items() if c.get('mode') == 'position' and not c.get('coupled')]
    # The measured start, inside the limits: a joint settled a hair past its
    # limit (a Valkyrie finger at -1e-6 rad on a 0 rad stop) would otherwise
    # be sent a target the contract refuses.
    home = {n: min(max(channels()[n]['measured'], channels()[n]['limits'][0]), channels()[n]['limits'][1])
            for n in joints}
    report['joints'] = joints
    report['initial'] = {n: round(v, 4) for n, v in home.items()}
    ok = True

    def move(name, target):
        send({name: target})
        start, inhibited, settled_at, errors, trace = time.monotonic(), False, None, [], []
        while time.monotonic() - start < args.settle_timeout:
            spin(0.05)
            c = channels()[name]
            if args.trace:
                trace.append(dict(t=round(time.monotonic() - start, 2), reference=c.get('reference'),
                                  measured={n: round(v['measured'], 4) for n, v in channels().items()}))
            inhibited |= bool(state.get('base_inhibited'))
            if abs(c['measured'] - target) < args.tolerance and settled_at is None:
                settled_at = time.monotonic() - start
            if state.get('fault'):
                break
            if settled_at is not None:
                errors.append(abs(c['measured'] - target))
                if time.monotonic() - start > settled_at + 1.0:
                    break
        result = dict(target=round(target, 4), settled_s=None if settled_at is None else round(settled_at, 2),
                      steady_error_rad=round(max(errors), 4) if errors else None, base_inhibited_seen=inhibited,
                      final=round(channels()[name]['measured'], 4))
        if settled_at is None:
            result['status'] = state.get('status')
        if args.trace:
            result['trace'] = trace
        return result

    def margin(lo, hi):
        """Limit margin: 0.05, or a tenth of a short range (e.g. 0.041 m fingers)."""
        return min(0.05, 0.1 * (hi - lo))

    for name in joints:
        lo, hi = channels()[name]['limits']
        m = margin(lo, hi)
        step = min(args.delta, 0.5 * (hi - lo))
        target = max(lo + m, min(hi - m, home[name] + step))
        out = move(name, target)
        back = move(name, home[name])
        phase = dict(joint=name, out=out, back=back)
        if out['settled_s'] is None and back['settled_s'] is not None:
            # Blocked in that direction (floor, own body): the servo is tested the other way.
            phase['blocked_direction'] = dict(target=round(target, 4), reached=out.get('final'))
            target = max(lo + m, min(hi - m, home[name] - step))
            out = phase['out'] = move(name, target)
            back = phase['back'] = move(name, home[name])
        # Settled means reached and then kept within twice the tolerance for a second.
        phase['passed'] = passed = (out['settled_s'] is not None and back['settled_s'] is not None
                                    and max(out['steady_error_rad'], back['steady_error_rad']) <= 2 * args.tolerance
                                    and out['base_inhibited_seen'])
        ok &= passed
        report['phases'].append(phase)
        if state.get('fault'):
            report['fault'] = dict(joint=name, reason=state['fault'],
                                   measured={n: round(c['measured'], 4) for n, c in channels().items()})
            save_progress()
            print(json.dumps(report, indent=1))
            node.destroy_node()
            rclpy.shutdown()
            return 1
        save_progress()

    def turned(name, rate, seconds):
        """Mean measured speed over *seconds* at a commanded rate, from positions."""
        send({name: rate})
        spin(0.5)
        begin, start = channels()[name]['measured'], time.monotonic()
        spin(seconds)
        return (channels()[name]['measured'] - begin) / (time.monotonic() - start)

    rates = [n for n, c in channels().items() if c.get('mode') == 'velocity']
    if rates:
        report['rate_phases'] = []
    for name in rates:
        rate = min(0.3, channels()[name]['limits'][1])
        forward, still, backward, rest = (turned(name, value, 2.0) for value in (rate, 0., -rate, 0.))
        # The plant may run slower than the wall clock: the direction and the
        # stop are checked, and the speed only from above.
        passed = (0.1 * rate < forward < 1.1 * rate and -1.1 * rate < backward < -0.1 * rate
                  and max(abs(still), abs(rest)) < 0.01)
        ok &= passed
        report['rate_phases'].append(dict(joint=name, commanded=rate, forward=round(forward, 4), stopped=round(still, 4),
                                          backward=round(backward, 4), stopped_again=round(rest, 4), passed=passed))

    # Stop part-way through a long move: the joint must hold where it is.
    # The joint with the widest range gives the longest move.
    name = max(joints, key=lambda n: channels()[n]['limits'][1] - channels()[n]['limits'][0])
    lo, hi = channels()[name]['limits']
    m = margin(lo, hi)
    far = max(lo + m, min(hi - m, home[name] + 1.5))
    send({name: far})
    spin(0.6)
    stop.wait_for_service(timeout_sec=5.0)
    future = stop.call_async(Trigger.Request())
    spin(0.5)
    held = channels()[name]['measured']
    spin(2.0)
    drift = abs(channels()[name]['measured'] - held)
    stop_ok = bool(future.done() and drift < 0.02 and abs(held - far) > 0.1)
    report['stop'] = dict(joint=name, held_at=round(held, 4), target_was=round(far, 4),
                          drift_after_rad=round(drift, 4), passed=stop_ok)
    ok &= stop_ok
    # Withhold the heartbeat during a long move: the plant must hold short of the target.
    spin(0.5)
    start = channels()[name]['measured']
    goal = lo + m if start - lo > hi - start else hi - m     # the far end of the range
    send({name: goal})
    spin(0.4)
    beating[0] = False
    spin(1.0)
    held = channels()[name]['measured']
    spin(2.0)
    drift = abs(channels()[name]['measured'] - held)
    watchdog_ok = drift < 0.02 and abs(held - goal) > 0.3
    report['watchdog'] = dict(joint=name, held_at=round(held, 4), target_was=round(goal, 4), drift_after_rad=round(drift, 4),
                              status=state.get('status'), passed=watchdog_ok)
    ok &= watchdog_ok
    beating[0] = True
    spin(0.5)
    for n in joints:          # leave the arm at its start pose
        send({n: home[n]})
        spin(0.2)
    spin(5.0)
    report['final_error_rad'] = round(max(abs(channels()[n]['measured'] - home[n]) for n in joints), 4)
    report['passed'] = bool(ok)
    print(json.dumps(report, indent=1))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
