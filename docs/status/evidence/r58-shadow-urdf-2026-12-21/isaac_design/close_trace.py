#!/usr/bin/env python3
"""R5.8 Shadow bench on a running launch: close a grasp (bench module's GRASP_STAGES, or a candidate JSON) and lift
5 cm, recording the measured articulation and the block truth every 0.2 s of simulated time (where the digits meet
the block on Isaac). Prints JSON. usage: close_trace.py [candidate JSON]"""
import json, sys, time
import rclpy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String
from robot_lab_utils.shadow_bench import GRASP_LIFT, GRASP_SECONDS, GRASP_STAGES, LIFT
candidate = json.loads(sys.argv[1]) if len(sys.argv) > 1 else dict(stages=GRASP_STAGES, seconds=GRASP_SECONDS)
rclpy.init(); node = rclpy.create_node('shadow_close_trace')
state, bodies, sim = {}, {}, [None]
node.create_subscription(String, '/molar/articulation/state', lambda m: state.update(json.loads(m.data)), 10)
node.create_subscription(String, '/simulation/free_bodies', lambda m: bodies.update(json.loads(m.data)), 10)
node.create_subscription(Clock, '/clock', lambda m: sim.__setitem__(0, m.clock.sec+m.clock.nanosec*1e-9), 10)
beat = node.create_publisher(Empty, '/molar/articulation/heartbeat', 10)
command = node.create_publisher(String, '/molar/articulation/command', 10)
node.create_timer(.1, lambda: beat.publish(Empty()))
rows, last = [], [-1.]


def spin(seconds, phase):
    while sim[0] is None:
        rclpy.spin_once(node, timeout_sec=.05)
    end = sim[0]+seconds
    while sim[0] < end:
        rclpy.spin_once(node, timeout_sec=.02)
        if sim[0]-last[0] >= .2:
            last[0] = sim[0]
            block = next((v for k, v in bodies.items() if 'grasp_block' in k), None)
            rows.append(dict(t=round(sim[0], 2), phase=phase, block=[round(v, 4) for v in block] if block else None,
                             fault=state.get('fault'), joints={c['name']: round(c['measured'], 3) for c in state.get('channels', [])}))


deadline = time.monotonic()+120
while time.monotonic() < deadline and not (state.get('initialized') and bodies):
    rclpy.spin_once(node, timeout_sec=.2)
spin(2., 'settle')
for phase, (targets, seconds) in [('lower', ({LIFT: GRASP_LIFT}, 2.))]+[
        ('close_%d' % n, (stage, s)) for n, (stage, s) in enumerate(zip(candidate['stages'], candidate['seconds']))]+[
        ('lift', ({LIFT: GRASP_LIFT+.05}, 3.))]:
    spin(.3, phase)
    command.publish(String(data=json.dumps(dict(plant_id=state['plant_id'], targets=targets))))
    spin(seconds, phase)
print(json.dumps(rows))
