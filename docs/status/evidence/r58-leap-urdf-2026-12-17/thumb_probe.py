#!/usr/bin/env python3
"""Thumb joints on a running LEAP bench with the hand raised clear of the block (2026-12-17): on Isaac the closed
thumb measured joint_12 1.89-1.90 (target 1.57) and joint_13 at its -0.47 limit in every run. This closes the same
stages in the air and prints the measured thumb after each, to tell self-contact from contact with the block.
With a JSON list of variants as argv[1] ({"index": MCP target, "thumb12": swing target}), each variant closes from
Home, is read, and opens fingers-then-thumb back to Home."""
import json, sys, time
import rclpy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String
from robot_lab_utils.leap_bench import GRASP_SECONDS, GRASP_STAGES

rclpy.init(); node = rclpy.create_node('leap_thumb_probe')
state = {}; sim = [None]
node.create_subscription(String, '/molar/articulation/state', lambda m: state.update(json.loads(m.data)), 10)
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


def thumb():
    return {c['name']: round(c['measured'], 3) for c in state['channels'] if c['name'] in ('joint_12', 'joint_13', 'joint_14', 'joint_15')}


deadline = time.monotonic()+120
while time.monotonic() < deadline and not state.get('initialized'):
    rclpy.spin_once(node, timeout_sec=.2)
spin(2.)
def send(targets, seconds):
    spin(.3); command.publish(String(data=json.dumps(dict(plant_id=state['plant_id'], targets=targets)))); spin(seconds)


home = {c['name']: c['target'] for c in state['channels']}
report = dict(home=thumb(), stages=[], variants=[])
variants = json.loads(sys.argv[1]) if len(sys.argv) > 1 else None
if variants is None:
    for stage, seconds in zip(GRASP_STAGES, GRASP_SECONDS):
        send(stage, seconds); report['stages'].append(dict(thumb=thumb(), fault=state.get('fault')))
for variant in variants or ():
    thumb_stage = dict(GRASP_STAGES[0], joint_12=variant.get('thumb12', GRASP_STAGES[0]['joint_12']))
    finger_stage = dict(GRASP_STAGES[1], joint_1=variant.get('index', GRASP_STAGES[1]['joint_1']))
    send(thumb_stage, GRASP_SECONDS[0]); after_thumb = thumb()
    send(finger_stage, GRASP_SECONDS[1]); after_fingers = thumb()
    index = next(c['measured'] for c in state['channels'] if c['name'] == 'joint_1')
    report['variants'].append(dict(variant=variant, after_thumb=after_thumb, after_fingers=after_fingers,
                                   index=round(index, 3), fault=state.get('fault')))
    if state.get('fault'):
        break
    send({k: home[k] for k in finger_stage}, 4.); send({k: home[k] for k in thumb_stage}, 5.)
print(json.dumps(report))
