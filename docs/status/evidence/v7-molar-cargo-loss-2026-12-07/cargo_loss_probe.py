"""Intentional cargo loss on a moving MOLAR (I17/V7): the fleet must latch Stop.

Runs against the November 20 cargo session (a loose 0.5 kg box on the stowed
deck, Gazebo ``fleet_facility``, Open-RMF). It enables RMF and sends MOLAR on
the L1 patrol. Once the box has been seen retained and MOLAR has been moving
for ``--after`` seconds, it moves the box off the deck to the floor beside the
robot through Gazebo's own ``set_pose`` service: the cargo is lost while the
robot drives. Recorded from the fleet state: when the cargo fault latched,
the member mode, the facility stop, and the robot's truth speed and travel
after the loss.

Pass: the fault latches within 2 s of the loss, MOLAR's truth speed falls
below 0.03 m/s within 5 s, it moves less than 0.3 m after the loss, and it
stays stopped (no new motion above 0.03 m/s) until the end of the watch.

    python3 cargo_loss_probe.py <output_dir> [budget_s]
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import String

AFTER_S = 10.0
WATCH_S = 20.0


def teleport(world, name, x, y, z):
    request = 'name: "%s", position: {x: %.4f, y: %.4f, z: %.4f}, orientation: {w: 1}' % (name, x, y, z)
    result = subprocess.run(['ign', 'service', '-s', '/world/%s/set_pose' % world, '--reqtype', 'ignition.msgs.Pose',
                             '--reptype', 'ignition.msgs.Boolean', '--timeout', '3000', '--req', request],
                            capture_output=True, text=True, timeout=20, env=dict(os.environ))
    return result.returncode, (result.stdout + result.stderr).strip()


def run(output, budget):
    rclpy.init()
    node = rclpy.create_node('molar_cargo_loss_probe')
    states = {}
    for name, topic in (('fleet', '/fleet/state'), ('facility', '/fleet/infrastructure/state'),
                        ('rmf', '/fleet/rmf/state')):
        node.create_subscription(String, topic,
                                 lambda message, key=name: states.update({key: json.loads(message.data)}), 10)
    control = node.create_publisher(String, '/fleet/rmf/control', 10)
    stop = node.create_publisher(String, '/fleet/command', 10)
    started = time.monotonic()
    phase, moving_since, loss, result = 'wait', None, None, dict(passed=False, reason='Deadline expired')
    samples, last = [], 0.

    def send(op, **data):
        control.publish(String(data=json.dumps(dict(session_id=states['fleet']['session_id'], op=op, **data))))

    try:
        with (output / 'trace.jsonl').open('w', buffering=1) as trace:
            while time.monotonic() - started < budget:
                rclpy.spin_once(node, timeout_sec=.05)
                if len(states) != 3:
                    continue
                now = time.monotonic()
                fleet, facility, rmf = (states[key] for key in ('fleet', 'facility', 'rmf'))
                member = next((m for m in fleet['members'] if m['id'] == 'molar'), None)
                if member is None:
                    continue
                body, cargo = member.get('truth') or {}, member.get('cargo') or {}
                if now - last >= .2:
                    trace.write(json.dumps(dict(wall=now - started, phase=phase, **states)) + '\n')
                    samples.append(dict(wall=now - started, x=body.get('x'), y=body.get('y'),
                                        linear=body.get('linear'), angular=body.get('angular'),
                                        fault=cargo.get('fault', ''), retained=cargo.get('retained'),
                                        mode=member.get('mode')))
                    last = now
                if phase == 'wait' and member.get('navigation_ready') and 'molar' in rmf.get('robots', []):
                    send('enable')
                    phase = 'enable'
                elif phase == 'enable' and facility.get('rmf_control_ready') and not fleet['traffic']['serial']:
                    send('patrol', robot='molar', waypoint='L1_landing')
                    phase = 'patrol'
                elif phase == 'patrol':
                    speed = abs(body.get('linear') or 0.)
                    moving_since = (moving_since or now) if speed > .05 and cargo.get('retained') else moving_since
                    if moving_since is not None and now - moving_since >= AFTER_S and speed > .02:
                        x, y = body['x'], body['y']
                        code, text = teleport(fleet['map'], 'fleet_cargo_molar', x, y + 1.2, .15)
                        loss = dict(wall=now - started, robot_xy=[x, y], robot_linear=body.get('linear'),
                                    set_pose_returncode=code, set_pose_output=text[-200:])
                        phase = 'watch'
                elif phase == 'watch' and now - started - loss['wall'] >= WATCH_S:
                    break
    except (Exception, KeyboardInterrupt) as exc:
        result['reason'] = repr(exc)
    finally:
        if rclpy.ok() and states.get('fleet'):
            stop.publish(String(data=json.dumps(dict(session_id=states['fleet']['session_id'],
                                                      op='all_stop', targets=[]))))
            node.destroy_node()
            rclpy.shutdown()
    if loss is not None:
        after = [s for s in samples if s['wall'] >= loss['wall']]
        fault_at = next((s['wall'] for s in after if s['fault']), None)
        slow_at = next((s['wall'] for s in after if s['linear'] is not None and abs(s['linear']) < .03), None)
        travel = max((math.dist(loss['robot_xy'], (s['x'], s['y'])) for s in after if s['x'] is not None), default=None)
        restarted = any(s['linear'] is not None and abs(s['linear']) > .03 for s in after
                        if slow_at is not None and s['wall'] > slow_at)
        result = dict(loss=loss, fault=next((s['fault'] for s in after if s['fault']), ''),
                      fault_after_s=None if fault_at is None else round(fault_at - loss['wall'], 2),
                      stopped_after_s=None if slow_at is None else round(slow_at - loss['wall'], 2),
                      travel_after_loss_m=None if travel is None else round(travel, 3),
                      moved_again=restarted, final_mode=after[-1]['mode'] if after else None,
                      watch_s=WATCH_S, samples_after_loss=len(after))
        result['passed'] = bool(loss['set_pose_returncode'] == 0 and fault_at is not None
                                and fault_at - loss['wall'] <= 2. and slow_at is not None
                                and slow_at - loss['wall'] <= 5. and travel is not None and travel < .3
                                and not restarted)
        result['reason'] = 'Cargo fault latched and MOLAR stopped' if result['passed'] else 'See fields'
    (output / 'cargo-loss-result.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    return result['passed']


if __name__ == '__main__':
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    raise SystemExit(0 if run(out, float(sys.argv[2]) if len(sys.argv) > 2 else 240.) else 1)
