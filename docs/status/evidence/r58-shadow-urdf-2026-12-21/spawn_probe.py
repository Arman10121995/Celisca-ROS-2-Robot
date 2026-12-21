#!/usr/bin/env python3
"""R5.8 Shadow bench: record the block truth and the measured articulation from launch, before any command, every 0.2 s
of simulated time for 20 s (why the block is off its post when the cycle starts). Prints JSON."""
import json, math, sys, time
import rclpy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
rclpy.init(); node = rclpy.create_node('shadow_spawn_probe')
state, bodies, sim = {}, {}, [None]
node.create_subscription(String, '/molar/articulation/state', lambda m: state.update(json.loads(m.data)), 10)
node.create_subscription(String, '/simulation/free_bodies', lambda m: bodies.update(json.loads(m.data)), 10)
node.create_subscription(Clock, '/clock', lambda m: sim.__setitem__(0, m.clock.sec+m.clock.nanosec*1e-9), 10)
rows, deadline, last = [], time.monotonic()+180, -1.
while time.monotonic() < deadline and (sim[0] is None or sim[0] < 20.):
    rclpy.spin_once(node, timeout_sec=.02)
    if sim[0] is not None and sim[0]-last >= .2 and bodies:
        last = sim[0]
        block = next((v for k, v in bodies.items() if 'grasp_block' in k), None)
        rows.append(dict(t=round(sim[0], 2), block=[round(v, 4) for v in block] if block else None,
                         status=state.get('status'), fault=state.get('fault'),
                         joints={c['name']: round(c['measured'], 3) for c in state.get('channels', [])}))
print(json.dumps(rows))
