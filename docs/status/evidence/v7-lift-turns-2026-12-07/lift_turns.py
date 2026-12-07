"""Two fleet robots take the Open-RMF lift in turn (V7), MOLAR and the Bumperbot `bravo`.

Session: `fleet_facility` (Gazebo), both on L0, both registered with the RMF
fleet adapter. Through the normal `/fleet/rmf/control` patrol interface:

1. MOLAR to `L1_landing` (up).
2. Once MOLAR has arrived on L1: MOLAR back to an L0 waypoint away from the
   lift, and at the same moment `bravo` to `L1_landing`. The lift serves
   one passenger at a time and L1 has a single landing, so bravo must wait
   until MOLAR has ridden down and left the car.
3. Once bravo has arrived on L1: bravo back to its L0 waypoint.

An arrival is judged from the fleet state: the robot's floor and active map,
its truth within 0.20 m of the waypoint, still (|v| < 0.03 m/s, |w| < 0.05
rad/s) for 1 s, idle with no RMF route. Recorded throughout: whether both
bodies were ever inside the car area at once (lift exclusivity) and the
smallest distance between the two robots while on the same floor.

Pass: all four arrivals, the lift never held both, and the robots stayed at
least 0.5 m apart (centre to centre) on a shared floor.

    python3 lift_turns.py <output_dir> [budget_s]
"""
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from rmf_lift_msgs.msg import LiftRequest
from std_msgs.msg import String

CAR = (2.8, 5.2, -1.2, 1.2)          # fleet_facility lift area (fleet_building_graph default)
NEAR_M, STILL_S, APART_M = .20, 1., .5


def inside_car(body):
    return CAR[0] <= body.get('x', math.inf) <= CAR[1] and CAR[2] <= body.get('y', math.inf) <= CAR[3]


def l0_waypoint(waypoints, spawn, landing):
    """The L0 waypoint nearest a spawn and at least 1.5 m from the landing."""
    rows = [w for w in waypoints if w['floor'] == 'L0' and not w['name'].startswith(('L0_', 'lift_'))
            and math.hypot(w['x'] - landing[0], w['y'] - landing[1]) >= 1.5]
    return min(rows, key=lambda w: math.hypot(w['x'] - spawn[0], w['y'] - spawn[1]))


def run(output, budget):
    rclpy.init()
    node = rclpy.create_node('lift_turns_probe')
    states, lift_events = {}, []
    for name, topic in (('fleet', '/fleet/state'), ('facility', '/fleet/infrastructure/state'),
                        ('rmf', '/fleet/rmf/state')):
        node.create_subscription(String, topic,
                                 lambda message, key=name: states.update({key: json.loads(message.data)}), 10)
    node.create_subscription(LiftRequest, '/lift_requests',
        lambda m: lift_events.append(dict(at=time.monotonic(), floor=m.destination_floor,
            door=m.door_state, type=m.request_type, session=m.session_id)), 100)
    control = node.create_publisher(String, '/fleet/rmf/control', 10)
    stop = node.create_publisher(String, '/fleet/command', 10)
    started = time.monotonic()
    phase, last, reason = 'wait', 0., 'Deadline expired'
    goals, settled, arrivals, sent = {}, {}, [], []
    both_in_car, closest = 0, math.inf
    targets, report_homes = {}, {}

    def send(robot, waypoint):
        control.publish(String(data=json.dumps(dict(session_id=states['fleet']['session_id'], op='patrol',
                                                    robot=robot, waypoint=waypoint))))
        goals[robot] = waypoint
        settled.pop(robot, None)
        sent.append(dict(wall=time.monotonic() - started, robot=robot, waypoint=waypoint))

    def arrived(robot, fleet, facility, rmf, now):
        member = next(m for m in fleet['members'] if m['id'] == robot)
        body = member.get('truth') or {}
        waypoint = targets[goals[robot]]
        floor = waypoint['floor']
        expected_map = 'map_L1.yaml' if floor == 'L1' else 'map.yaml'
        ok = (facility.get('robot_floors', {}).get(robot) == floor
              and Path(facility.get('active_robot_maps', {}).get(robot) or '').name == expected_map
              and math.hypot(body.get('x', math.inf) - waypoint['x'], body.get('y', math.inf) - waypoint['y']) < NEAR_M
              and abs(body.get('linear', math.inf)) < .03 and abs(body.get('angular', math.inf)) < .05
              and member['mode'] == 'idle' and not rmf.get('routes', {}).get(robot))
        settled[robot] = (settled.get(robot) or now) if ok else None
        if settled[robot] is not None and now - settled[robot] >= STILL_S:
            arrivals.append(dict(robot=robot, waypoint=goals[robot], floor=floor, body=body,
                                 wall_s=round(now - started, 1)))
            goals.pop(robot)
            return True
        return False

    try:
        with (output / 'trace.jsonl').open('w', buffering=1) as trace:
            while time.monotonic() - started < budget:
                rclpy.spin_once(node, timeout_sec=.05)
                if len(states) != 3:
                    continue
                now = time.monotonic()
                fleet, facility, rmf = (states[key] for key in ('fleet', 'facility', 'rmf'))
                members = {m['id']: m for m in fleet['members']}
                if not {'molar', 'bravo'} <= set(members):
                    continue
                bodies = {robot: members[robot].get('truth') or {} for robot in ('molar', 'bravo')}
                floors = facility.get('robot_floors', {})
                if all(inside_car(b) for b in bodies.values()):
                    both_in_car += 1
                if floors.get('molar') == floors.get('bravo') and all('x' in b for b in bodies.values()):
                    closest = min(closest, math.hypot(bodies['molar']['x'] - bodies['bravo']['x'],
                                                      bodies['molar']['y'] - bodies['bravo']['y']))
                if now - last >= .3:
                    trace.write(json.dumps(dict(wall=now - started, phase=phase, **states)) + '\n')
                    last = now
                if phase == 'wait' and all(members[r].get('navigation_ready') for r in ('molar', 'bravo')) \
                        and {'molar', 'bravo'} <= set(rmf.get('robots', [])):
                    control.publish(String(data=json.dumps(dict(session_id=fleet['session_id'], op='enable'))))
                    phase = 'enable'
                elif phase == 'enable' and facility.get('rmf_control_ready') and not fleet['traffic']['serial']:
                    waypoints = {w['name']: w for w in rmf['waypoints']}
                    landing = (waypoints['L0_landing']['x'], waypoints['L0_landing']['y'])
                    homes = {robot: l0_waypoint(rmf['waypoints'], (bodies[robot]['x'], bodies[robot]['y']), landing)
                             for robot in ('molar', 'bravo')}
                    targets.update(waypoints)
                    report_homes = {robot: w['name'] for robot, w in homes.items()}
                    (output / 'homes.json').write_text(json.dumps(report_homes) + '\n')
                    send('molar', 'L1_landing')
                    phase = 'molar_up'
                elif phase == 'molar_up':
                    if arrived('molar', fleet, facility, rmf, now):
                        send('molar', report_homes['molar'])
                        send('bravo', 'L1_landing')
                        phase = 'swap'
                elif phase == 'swap':
                    for robot in [r for r in ('molar', 'bravo') if r in goals]:
                        arrived(robot, fleet, facility, rmf, now)
                    if 'bravo' not in goals:          # bravo is up: send it home
                        send('bravo', report_homes['bravo'])
                        phase = 'bravo_down'
                elif phase == 'bravo_down':
                    for robot in [r for r in ('molar', 'bravo') if r in goals]:
                        arrived(robot, fleet, facility, rmf, now)
                    if not goals:
                        phase, reason = 'completed', 'Both robots rode the lift up and back in turn'
                        break
                if phase not in ('wait', 'enable') and not rmf.get('enabled'):
                    raise RuntimeError('RMF ownership was lost')
    except (Exception, KeyboardInterrupt) as exc:
        reason = repr(exc)
    finally:
        if rclpy.ok() and states.get('fleet'):
            stop.publish(String(data=json.dumps(dict(session_id=states['fleet']['session_id'],
                                                      op='all_stop', targets=[]))))
        order = [(a['robot'], a['floor']) for a in arrivals]
        passed = (phase == 'completed' and len(arrivals) == 4 and both_in_car == 0 and closest >= APART_M)
        report = dict(passed=passed, phase=phase, reason=reason, arrivals=arrivals, arrival_order=order,
                      sent=sent, both_in_car_samples=both_in_car,
                      closest_same_floor_m=None if closest == math.inf else round(closest, 3),
                      lift_events=lift_events, **states)
        (output / 'mission.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(dict(passed=passed, phase=phase, reason=reason, arrival_order=order,
                              both_in_car_samples=both_in_car, closest_same_floor_m=report['closest_same_floor_m'],
                              arrivals=[(a['robot'], a['floor'], a['wall_s']) for a in arrivals])))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return passed


if __name__ == '__main__':
    raise SystemExit(0 if run(Path(sys.argv[1]), float(sys.argv[2]) if len(sys.argv) > 2 else 900.) else 1)
