#!/usr/bin/env python3
"""Fly one multi-drone X500 session through every group mode and judge it with simulator truth.

Starts ``aerial_swarm.launch.py`` itself and acts as its operator: check,
takeoff, formation, formation route, dispersion, rendezvous, flocking, a
formation that loses a member, and finally a lost operator. The commands go to
the topics that the GUI uses. Distances, speeds and durations come from the
simulator's body poses and their stamps, never from the drones' estimates.

    python3 scripts/aerial_swarm_probe.py --members 3 --output /workspace/.../flight.json
"""
import argparse
import itertools
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

# Fixed on 2027-01-02, before the first flight of this probe.
SLOT_ERROR_M = .35
STILL_SPEED_M_S = .15
HOLD_S = 2.
MIN_SEPARATION_M = 1.8
COLUMN_M = 2.15
DISPERSED_GROWTH_M = 1.
DISPERSED_MIN_M = 4.
GATHERED_MAX_M = 3.5
FLOCK_TRAVEL_M = 2.
FLOCK_SPREAD_DEG = 20.
AIRBORNE_M = .3
LANDED_M = .15
SETTLE_LIMIT_S = 90.
LAND_LIMIT_S = 60.
DRIFT_S = {'dispersion': 30., 'rendezvous': 30., 'flocking': 20.}
ALTITUDE_M = 3.5
STEPS = ('takeoff', 'formation', 'route', 'dispersion', 'rendezvous', 'flocking',
         'reformation', 'member_loss', 'operator_loss')


def distances(points):
    """Smallest and largest distance between any two drones."""
    values = [math.dist(a, b) for a, b in itertools.combinations(points.values(), 2)]
    return min(values), max(values)


def slot_error(points, slots):
    return max(math.dist(points[name], slot) for name, slot in slots.items())


def flock_motion(before, after):
    """Horizontal travel of the group's centre, and the largest angle between it and a member's path."""
    moves = {name: [after[name][k]-before[name][k] for k in (0, 1)] for name in before}
    mean = [sum(m[k] for m in moves.values())/len(moves) for k in (0, 1)]
    spread = 0.
    for move in moves.values():
        angle = math.atan2(move[1], move[0])-math.atan2(mean[1], mean[0])
        spread = max(spread, abs(math.degrees(math.atan2(math.sin(angle), math.cos(angle)))))
    return math.hypot(*mean), spread


def judge(report):
    """Reasons why the flight fails; an empty list is a pass."""
    steps, reasons = report['steps'], []
    for name in STEPS:
        if name not in steps:
            reasons.append(name+': not reached')
        elif not steps[name].get('done'):
            reasons.append(name+': '+steps[name].get('reason', 'not done'))

    def value(step, key):
        return steps.get(step, {}).get(key)
    if value('dispersion', 'done'):
        before, after = value('dispersion', 'before')[0], value('dispersion', 'after')[0]
        if after-before < DISPERSED_GROWTH_M or after < DISPERSED_MIN_M:
            reasons.append(f'dispersion: nearest pair {before:.2f} -> {after:.2f} m')
    if value('rendezvous', 'done'):
        before, after = value('rendezvous', 'before')[1], value('rendezvous', 'after')[1]
        if after >= before or after > GATHERED_MAX_M:
            reasons.append(f'rendezvous: widest pair {before:.2f} -> {after:.2f} m')
    if value('flocking', 'done'):
        travel, spread = value('flocking', 'travel_m'), value('flocking', 'spread_deg')
        if travel < FLOCK_TRAVEL_M or spread > FLOCK_SPREAD_DEG:
            reasons.append(f'flocking: travelled {travel:.2f} m, directions differ by {spread:.0f} deg')
    if value('member_loss', 'done') and value('member_loss', 'column_m') < COLUMN_M:
        reasons.append(f"member_loss: {value('member_loss', 'column_m'):.2f} m from the lost drone's column")
    separation = report.get('minimum_separation_m')
    if separation is None or separation < MIN_SEPARATION_M:
        reasons.append('separation: '+('not measured' if separation is None else f'{separation:.2f} m'))
    return reasons


class Failed(Exception):
    pass


def fly(args, report, launch):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    names = ['air'+str(k+1) for k in range(args.members)]

    class Operator(Node):
        def __init__(self):
            super().__init__('aerial_swarm_probe')
            self.state, self.state_at, self.session, self.alive = None, 0., '', True
            self.truth = {n: [] for n in names}
            self.ground, self.separation, self.trace = {}, None, []
            self.command = self.create_publisher(String, '/aerial_swarm/command', 10)
            self.beat = self.create_publisher(String, '/aerial_swarm/operator_heartbeat', 10)
            self.create_subscription(String, '/aerial_swarm/state', self.observe_state, 10)
            for name in names:
                self.create_subscription(Odometry, f'/swarm/{name}/px4/odometry_truth',
                                         lambda msg, n=name: self.observe_truth(n, msg), qos_profile_sensor_data)
            self.create_timer(.15, self.heartbeat)

        def observe_state(self, msg):
            self.state, self.state_at = json.loads(msg.data), time.monotonic()
            self.session = self.state['session_id']

        def heartbeat(self):
            if self.session and self.alive:
                self.beat.publish(String(data=json.dumps(dict(session_id=self.session, operator_id='probe'))))

        def observe_truth(self, name, msg):
            p = msg.pose.pose.position
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            rows = self.truth[name]
            if rows and stamp <= rows[-1][0]:
                return
            rows.append((stamp, p.x, p.y, p.z))
            del rows[:-2000]
            self.ground.setdefault(name, p.z)
            if not self.trace or stamp-self.trace[-1]['t'] >= .2:
                self.trace.append(dict(t=round(stamp, 3), **{
                    n: [round(v, 3) for v in r[-1][1:]] for n, r in self.truth.items() if r}))
            for other, peer in self.truth.items():
                if other == name or not peer or abs(peer[-1][0]-stamp) > .1:
                    continue
                if min(p.z-self.ground[name], peer[-1][3]-self.ground[other]) < AIRBORNE_M:
                    continue
                gap = math.dist(rows[-1][1:], peer[-1][1:])
                if self.separation is None or gap < self.separation['m']:
                    self.separation = dict(m=gap, pair=sorted((name, other)), t=stamp)

        def sim(self):
            return max((r[-1][0] for r in self.truth.values() if r), default=0.)

        def points(self, chosen):
            return {n: self.truth[n][-1][1:] for n in chosen}

        def speed(self, name):
            """Mean speed over the last 0.5 s of simulated time."""
            rows = self.truth[name]
            old = next((r for r in reversed(rows) if rows[-1][0]-r[0] >= .5), None)
            return math.inf if old is None else math.dist(rows[-1][1:], old[1:])/(rows[-1][0]-old[0])

        def member(self, name):
            return next(m for m in self.state['members'] if m['id'] == name)

        def phase(self, name):
            return (self.member(name)['status'] or {}).get('phase')

        def landed(self, name):
            status = self.member(name)['status'] or {}
            return (status.get('armed') is False and status.get('landed_state') == 1
                    and self.truth[name][-1][3]-self.ground[name] < LANDED_M)

        def send(self, op, chosen=None, **data):
            self.command.publish(String(data=json.dumps(dict(
                session_id=self.session, operator_id='probe', op=op, targets=chosen or names, **data))))

        def spin(self, seconds):
            """Run for *seconds* of simulated time."""
            self.until(lambda: False, seconds, raises=False)

        def until(self, done, limit_s, what='', hold_s=0., raises=True):
            """Wait until *done* held for *hold_s*; *limit_s* is simulated time, eight times it the wall limit."""
            started, wall, since = self.sim(), time.monotonic(), None
            while True:
                rclpy.spin_once(self, timeout_sec=.05)
                if launch.poll() is not None:
                    raise Failed('the session ended')
                now = self.sim()
                if done():
                    since = now if since is None else since
                    if now-since >= hold_s:
                        return now-started
                else:
                    since = None
                if now-started > limit_s or time.monotonic()-wall > 8*limit_s:
                    if raises:
                        raise Failed(f'{what} not within {limit_s:.0f} s; {self.state and self.state["reason"]}')
                    return now-started

        def settle(self, mode, chosen):
            """Time until every chosen drone is still and in its slot."""
            def in_place():
                slots = self.state['slots']
                return (self.state['mode'] == mode and set(slots) == set(chosen)
                        and slot_error(self.points(chosen), slots) <= SLOT_ERROR_M
                        and all(self.speed(n) <= STILL_SPEED_M_S for n in chosen))
            try:
                took = self.until(in_place, SETTLE_LIMIT_S, 'formation settled', HOLD_S)
            finally:
                points, slots = self.points(chosen), self.state['slots']
                found = dict(points=points, slots=slots, estimates={n: self.member(n)['position'] for n in chosen})
                if set(slots) == set(chosen):
                    found['slot_error_m'] = slot_error(points, slots)
                report['last_settle'] = found
            return dict(found, settle_sim_s=took)

        def drift(self, mode, **data):
            before = self.points(names)
            self.send(mode, **data)
            self.until(lambda: self.state['mode'] == mode, 10., mode+' accepted')
            self.spin(DRIFT_S[mode])
            if self.state['mode'] != mode:
                raise Failed('mode ended: '+self.state['reason'])
            after = self.points(names)
            return before, after, dict(before=distances(before), after=distances(after), points=after)

    rclpy.init()
    node = Operator()

    def step(name, action):
        started = node.sim()
        report['steps'][name] = row = dict(done=False, start_sim_s=started)
        try:
            row.update(action() or {}, done=True)
        except Failed as exc:
            row['reason'] = str(exc)
            raise
        finally:
            row['duration_sim_s'] = node.sim()-started
            print(f"{name}: {'done' if row['done'] else row.get('reason')}", flush=True)

    def takeoff():
        for attempt in range(3):
            previous, requested = {n: node.member(n)['last_service'] for n in names}, time.monotonic()
            node.send('check')
            # The controller gives up on a check after 25 s; the same refusal twice looks like no answer.
            node.until(lambda: all(node.member(n)['last_service'] not in (None, previous[n]) for n in names)
                       or time.monotonic()-requested > 27., 40., 'takeoff check')
            if all(node.member(n)['last_service']['accepted'] for n in names):
                break
        else:
            raise Failed('check refused: '+'; '.join(str(node.member(n)['last_service']) for n in names))
        node.send('takeoff')
        node.until(lambda: all(node.phase(n) == 'flying' for n in names), 60., 'all flying', HOLD_S)
        return dict(check_attempts=attempt+1)

    def formation(x, **data):
        node.send('formation', spacing=3., x=x, y=0., z=ALTITUDE_M, **data)
        node.until(lambda: node.state['mode'] == 'formation', 10., 'formation accepted')
        return node.settle('formation', names)

    def route():
        anchors = [[-2., 0., ALTITUDE_M], [-2., 0., ALTITUDE_M+1.]]
        node.send('plan_route', spacing=3., anchors=anchors)
        node.until(lambda: node.state['route']['phase'] in ('planned', 'failed'), 20., 'route planned')
        if node.state['route']['phase'] == 'failed':
            raise Failed(node.state['reason'])
        node.send('execute_route')
        legs, slots = {}, {}

        def finished():
            if node.state['mode'] == 'route' and node.state['slots']:
                anchor = tuple(node.state['anchor'])
                slots[anchor] = node.state['slots']
            for anchor, targets in slots.items():
                if slot_error(node.points(names), targets) <= SLOT_ERROR_M:
                    legs.setdefault(anchor, node.sim())
            return node.state['route']['phase'] in ('completed', 'canceled')
        node.until(finished, 2*SETTLE_LIMIT_S, 'route finished')
        if node.state['route']['phase'] != 'completed':
            raise Failed('route canceled: '+node.state['reason'])
        if len(legs) < len(anchors):
            raise Failed(f'truth confirms {len(legs)} of {len(anchors)} anchors')
        return dict(anchors=[list(a) for a in legs])

    def spread():
        return node.drift('dispersion', spacing=5.)[2]

    def gather():
        return node.drift('rendezvous', spacing=3.)[2]

    def flock():
        before, after, row = node.drift('flocking', spacing=3.)
        travel, angle = flock_motion(before, after)
        return dict(row, travel_m=travel, spread_deg=angle)

    def lose_member():
        # The middle drone of three, or one of the middle two of four: its neighbours must pass or make room.
        line = sorted(names, key=lambda n: node.points(names)[n][1])
        lost = line[1]
        rest = [n for n in names if n != lost]
        client = node.create_client(Trigger, f'/swarm/{lost}/px4/land')
        if not client.wait_for_service(timeout_sec=5.):
            raise Failed('no land service on '+lost)
        client.call_async(Trigger.Request())
        node.until(lambda: lost in node.state['lost_columns'], 20., 'loss noticed')
        row = dict(node.settle('formation', rest), lost=lost, anchor=node.state['anchor'])
        row['lost_landed_sim_s'] = node.until(lambda: node.landed(lost), LAND_LIMIT_S, lost+' landed')
        points = node.points(names)
        return dict(row, column_m=min(math.dist(points[n][:2], points[lost][:2]) for n in rest))

    def lose_operator():
        node.alive = False
        took = node.until(lambda: all(node.landed(n) for n in names), LAND_LIMIT_S, 'all landed')
        return dict(landed_sim_s=took)

    try:
        node.until(lambda: node.state is not None and all(node.truth[n] for n in names) and
                   all(m['ready'] and m['status'].get('takeoff_ready') for m in node.state['members']),
                   150., 'drones ready')
        report['ready_wall_s'] = time.time()-report['started']
        report['session_directory'] = node.state['directory']
        for name, action in (('takeoff', takeoff), ('formation', lambda: formation(0.)), ('route', route),
                             ('dispersion', spread), ('rendezvous', gather), ('flocking', flock),
                             ('reformation', lambda: formation(0., loss_policy='replan')),
                             ('member_loss', lose_member), ('operator_loss', lose_operator)):
            step(name, action)
    except Failed as exc:
        report['stopped'] = str(exc)
        node.alive = False  # The drones land when the operator is gone.
        try:
            node.until(lambda: all(node.landed(n) for n in names), LAND_LIMIT_S, 'landed after the failure')
        except (Failed, TypeError, IndexError):
            pass
    finally:
        if node.separation:
            report.update(minimum_separation_m=node.separation['m'], minimum_separation=node.separation)
        Path(str(args.output)+'.trace.json').write_text(json.dumps(node.trace))
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--members', type=int, choices=(3, 4), required=True)
    parser.add_argument('--map', default='nav_empty')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    session = args.output.with_suffix('.session.yaml')
    session.write_text('schema_version: 1\nmap: '+args.map+'\nspacing: 3.0\n'
                       'estimator:\n  height_reference: rangefinder\nmembers:\n'
                       + ''.join(f'  - id: air{k+1}\n' for k in range(args.members)))
    report = dict(members=args.members, map=args.map, started=time.time(), steps={})
    log = args.output.with_suffix('.launch.log').open('w')
    launch = subprocess.Popen(['ros2', 'launch', 'robot_lab_bringup', 'aerial_swarm.launch.py',
                               'session:='+str(session), 'map_name:='+args.map, 'gui:=false'],
                              stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        fly(args, report, launch)
    finally:
        for signum, patience in ((signal.SIGINT, 45.), (signal.SIGTERM, 30.), (signal.SIGKILL, 5.)):
            if launch.poll() is not None:
                break
            os.killpg(launch.pid, signum)
            try:
                launch.wait(patience)
            except subprocess.TimeoutExpired:
                report['launch_needed'] = signal.Signals(signum).name
        log.close()
        report['failures'] = judge(report)
        report['passed'] = not report['failures']
        report['wall_s'] = time.time()-report['started']
        args.output.write_text(json.dumps(report, indent=1)+'\n')
        print(json.dumps(dict(passed=report['passed'], failures=report['failures'])))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
