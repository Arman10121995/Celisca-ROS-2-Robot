#!/usr/bin/env python3
"""The December 17 LEAP thumb probe (../r58-leap-urdf-2026-12-17/thumb_probe.py, default path) with the block's truth
recorded too (2026-12-20). That probe closed the grasp with the hand at Home (lift 0.1, "raised clear of the block")
and read the thumb after each stage; it did not check that the block was clear. Through the lab articulation
interface only; prints JSON.
With a JSON candidate as argv[1] ({"stages": [{joint: target}, ...], "seconds": [...]}) it closes those stages
instead of the bench grasp (the Isaac-in-the-loop screen).
"""
import json, math, sys, time
import rclpy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String
from robot_lab_utils.leap_bench import GRASP_SECONDS, GRASP_STAGES

rclpy.init(); node = rclpy.create_node('leap_thumb_block_probe')
state, bodies, sim = {}, {}, [None]
node.create_subscription(String, '/molar/articulation/state', lambda m: state.update(json.loads(m.data)), 10)
node.create_subscription(String, '/simulation/free_bodies', lambda m: bodies.update(json.loads(m.data)), 10)
node.create_subscription(Clock, '/clock', lambda m: sim.__setitem__(0, m.clock.sec+m.clock.nanosec*1e-9), 10)
beat = node.create_publisher(Empty, '/molar/articulation/heartbeat', 10)
command = node.create_publisher(String, '/molar/articulation/command', 10)
node.create_timer(.1, lambda: beat.publish(Empty()))


def spin(seconds):
    while sim[0] is None:
        rclpy.spin_once(node, timeout_sec=.05)
    end = sim[0]+seconds
    while sim[0] < end:
        rclpy.spin_once(node, timeout_sec=.02)


def block():
    for name, pose in bodies.items():
        if name == 'grasp_block' or name.endswith('grasp_block'):
            x, y, z, qw, qx, qy, qz = pose
            return dict(x=round(x, 4), y=round(y, 4), z=round(z, 4),
                        tilt=round(math.acos(max(-1., min(1., 1-2*(qx*qx+qy*qy)))), 4))
    return None


def joints():
    return {c['name']: round(c['measured'], 4) for c in state['channels']}


deadline = time.monotonic()+120
while time.monotonic() < deadline and not (state.get('initialized') and block()):
    rclpy.spin_once(node, timeout_sec=.2)
spin(2.)
report = dict(start=dict(joints=joints(), block=block()), stages=[])
candidate = json.loads(sys.argv[1]) if len(sys.argv) > 1 else {}
report['candidate'] = candidate
for stage, seconds in zip(candidate.get('stages', GRASP_STAGES), candidate.get('seconds', GRASP_SECONDS)):
    spin(.3); command.publish(String(data=json.dumps(dict(plant_id=state['plant_id'], targets=stage)))); spin(seconds)
    report['stages'].append(dict(joints=joints(), block=block(), fault=state.get('fault')))
print(json.dumps(report))
