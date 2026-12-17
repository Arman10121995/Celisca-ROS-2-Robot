#!/usr/bin/env python3
"""R5.8: bench-hand grasp cycle on a running launch (asset_<hand>_bench, map <hand>_bench), judged by truth.

The Allegro cycle (r58-allegro-urdf-2026-12-10/allegro_cycle.py) for any hand_bench module, whose GRASP_STAGES close
in order, each for its GRASP_SECONDS (the Allegro's were 5 s and 4 s), and whose optional RELEASE_STAGES open to Home in
order, each for its RELEASE_SECONDS, with any RELEASE_HOLD joints of that stage commanded to their measured angle
(otherwise every grasp joint opens at once for 6 s, as for the Allegro).
Through the lab articulation interface only (/molar/articulation/{state,heartbeat,command}): lower the lift to the
grasp height, close in GRASP_STAGES order, lift 5 cm, hold 3 s, lower back, open to Home, raise. The block's pose
comes from /simulation/free_bodies. Pass (as the MuJoCo hand receipts, by truth instead of contact forces):
  grasp    - the block moves less than 10 mm while the hand closes
  lift     - the block rises 50 mm +- 10 mm with the hand, off its post
  hold     - over 3 s the block slips less than 10 mm against the hand and tilts less than 0.15 rad
  return   - lowered, the block is back on its post within 5 mm of its start height
  release  - opening and raising the hand moves the set-down block less than 5 mm and leaves it upright (0.15 rad);
             judged against the returned pose, since the grasp check already bounds the shift while closing; it must
             also hold 3 s after the raise (settled), stricter than the Allegro cycle (2026-12-17)
Phases wait simulated time (/clock). Prints the report as JSON. usage: hand_cycle.py <bench module, e.g. leap_bench>
"""
import importlib, json, math, sys, time
import rclpy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String
bench = importlib.import_module('robot_lab_utils.'+sys.argv[1])
GRASP, GRASP_LIFT, GRASP_STAGES, LIFT = bench.GRASP, bench.GRASP_LIFT, bench.GRASP_STAGES, bench.LIFT
GRASP_SECONDS = getattr(bench, 'GRASP_SECONDS', (5., 4.))

BLOCK = 'grasp_block'
rclpy.init(); node = rclpy.create_node('hand_bench_cycle')
state, bodies = {}, {}
node.create_subscription(String, '/molar/articulation/state', lambda m: state.update(json.loads(m.data)), 10)
node.create_subscription(String, '/simulation/free_bodies', lambda m: bodies.update(json.loads(m.data)), 10)
beat = node.create_publisher(Empty, '/molar/articulation/heartbeat', 10)
command = node.create_publisher(String, '/molar/articulation/command', 10)
node.create_timer(.1, lambda: beat.publish(Empty()))
sim = [None]
node.create_subscription(Clock, '/clock', lambda m: sim.__setitem__(0, m.clock.sec+m.clock.nanosec*1e-9), 10)


def spin(seconds):
    """Wait the given simulated seconds (the backends may run slower than real time)."""
    while sim[0] is None:
        rclpy.spin_once(node, timeout_sec=.05)
    end = sim[0]+seconds
    while sim[0] < end:
        rclpy.spin_once(node, timeout_sec=.02)


def block():
    for name, pose in bodies.items():
        if name == BLOCK or name.startswith(BLOCK+'::') or name.endswith('/'+BLOCK):
            x, y, z, qw, qx, qy, qz = pose
            tilt = math.acos(max(-1., min(1., 1-2*(qx*qx+qy*qy))))   # angle between body z and world z
            return dict(x=x, y=y, z=z, tilt=tilt)
    return None


def channel(name):
    return next((c for c in state.get('channels', []) if c['name'] == name), {})


def send(targets, seconds):
    spin(.3)
    command.publish(String(data=json.dumps(dict(plant_id=state['plant_id'], targets=targets))))
    spin(seconds)
    return dict(status=state.get('status'), fault=state.get('fault'))


report = dict(phases={}, samples={})
deadline = time.monotonic()+120
while time.monotonic() < deadline and not (state.get('initialized') and block()):
    rclpy.spin_once(node, timeout_sec=.2)
if not state.get('initialized') or not block():
    report.update(passed=False, error='no articulation state or block truth', state=state.get('status'), bodies=sorted(bodies))
    print(json.dumps(report)); sys.exit(1)
spin(2.)
home = {c['name']: c['target'] for c in state['channels']}
start = block(); report['samples']['start'] = start
report['phases']['lower'] = send({LIFT: GRASP_LIFT}, 2.)
for number, (stage, seconds) in enumerate(zip(GRASP_STAGES, GRASP_SECONDS)):
    report['phases']['close_%d' % number] = send(stage, seconds); report['samples']['close_%d' % number] = block()
closed = block(); report['samples']['closed'] = closed
report['closed_joints'] = {c['name']: round(c['measured'], 3) for c in state['channels']}
lift0 = channel(LIFT).get('measured')
report['phases']['lift'] = send({LIFT: GRASP_LIFT+.05}, 1.5)
lifted = block(); lift1 = channel(LIFT).get('measured'); report['samples']['lifted'] = lifted
holds = []
for _ in range(30):
    spin(.1); b = block(); holds.append((b['z']-channel(LIFT).get('measured', lift1), b['tilt'], b['x'], b['y']))
held = block(); report['samples']['held'] = held
report['phases']['return'] = send({LIFT: GRASP_LIFT}, 2.)
returned = block(); report['samples']['returned'] = returned
for number, (group, seconds, hold) in enumerate(zip(getattr(bench, 'RELEASE_STAGES', (tuple(GRASP),)),
                                                   getattr(bench, 'RELEASE_SECONDS', (6.,)),
                                                   getattr(bench, 'RELEASE_HOLD', ((),)))):
    targets = dict({k: home[k] for k in group}, **{k: channel(k)['measured'] for k in hold})
    report['phases']['open_%d' % number] = send(targets, seconds); report['samples']['open_%d' % number] = block()
report['phases']['raise'] = send({LIFT: home[LIFT]}, 2.)
released = block(); report['samples']['released'] = released
spin(3.); settled = block(); report['samples']['settled'] = settled
offset = [h[0] for h in holds]
checks = dict(
    grasp=math.dist((closed['x'], closed['y'], closed['z']), (start['x'], start['y'], start['z'])) < .010,
    lift=abs((lifted['z']-start['z'])-.05) < .010,
    hold=max(offset)-min(offset) < .010 and max(h[1] for h in holds) < .15
         and math.dist((held['x'], held['y']), (lifted['x'], lifted['y'])) < .010,
    returned=abs(returned['z']-start['z']) < .005,
    release=math.dist((released['x'], released['y'], released['z']), (returned['x'], returned['y'], returned['z'])) < .005
            and released['tilt'] < .15
            and math.dist((settled['x'], settled['y'], settled['z']), (returned['x'], returned['y'], returned['z'])) < .005
            and settled['tilt'] < .15)
report.update(checks=checks, passed=all(checks.values()), lift_measured=[lift0, lift1],
              rise_m=round(lifted['z']-start['z'], 4), hold_slip_m=round(max(offset)-min(offset), 4),
              hold_max_tilt_rad=round(max(h[1] for h in holds), 4),
              release_motion_m=round(math.dist((released['x'], released['y'], released['z']), (returned['x'], returned['y'], returned['z'])), 4),
              final_offset_from_start_m=round(math.dist((released['x'], released['y'], released['z']), (start['x'], start['y'], start['z'])), 4),
              grasp_shift_m=round(math.dist((closed['x'], closed['y'], closed['z']), (start['x'], start['y'], start['z'])), 4),
              faults=[p['fault'] for p in report['phases'].values() if p.get('fault')])
print(json.dumps(report, indent=1))
sys.exit(0 if report['passed'] else 2)
