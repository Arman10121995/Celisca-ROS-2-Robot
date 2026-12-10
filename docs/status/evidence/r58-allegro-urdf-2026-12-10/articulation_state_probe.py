#!/usr/bin/env python3
"""Read /molar/articulation/state for 20 s on a running launch; print initialized, fault, status and measured joints."""
import json, time
import rclpy
from std_msgs.msg import Empty, String
rclpy.init(); node = rclpy.create_node('articulation_state_probe'); state = {}
node.create_subscription(String, '/molar/articulation/state', lambda m: state.update(json.loads(m.data)), 10)
beat = node.create_publisher(Empty, '/molar/articulation/heartbeat', 10); node.create_timer(.1, lambda: beat.publish(Empty()))
end = time.monotonic()+20
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=.1)
print(json.dumps(dict(initialized=state.get('initialized'), fault=state.get('fault'), status=state.get('status'),
                      measured={c['name']: round(c['measured'], 4) for c in state.get('channels', []) if c.get('measured') is not None})))
