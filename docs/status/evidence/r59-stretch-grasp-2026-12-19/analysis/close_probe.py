"""Hold the fingers open at 0.3 rad and swing the wrist in steps; log both fingers, all at 10 Hz."""
import json, sys, time, rclpy
from std_msgs.msg import String, Empty
rclpy.init(); n = rclpy.create_node('stretch_swing'); arm = {}
n.create_subscription(String, '/molar/articulation/state', lambda m: arm.update(json.loads(m.data)), 10)
cmd = n.create_publisher(String, '/molar/articulation/command', 1); hb = n.create_publisher(Empty, '/molar/articulation/heartbeat', 1)
out = open(sys.argv[1], 'w')
steps = [('open', dict(joint_gripper_finger_right=.3), 6),
         ('lift', dict(joint_lift=.8, joint_gripper_finger_right=.3), 10),
         ('pitch', dict(joint_wrist_pitch=-1.57, joint_gripper_finger_right=.3), 8),
         ('roll', dict(joint_wrist_roll=1.56, joint_gripper_finger_right=.3), 8),
         ('close', dict(joint_gripper_finger_right=.0), 6), ('half', dict(joint_gripper_finger_right=.13), 5)]
t0 = time.time()
while time.time() - t0 < 30 and not arm.get('plant_id'):
    hb.publish(Empty()); rclpy.spin_once(n, timeout_sec=.1)
for name, targets, seconds in steps:
    end = time.time() + seconds
    while time.time() < end:
        hb.publish(Empty())
        cmd.publish(String(data=json.dumps(dict(plant_id=arm['plant_id'], targets=targets))))
        rclpy.spin_once(n, timeout_sec=.1)
        ch = {c['name']: c for c in arm.get('channels', [])}
        out.write(json.dumps(dict(t=round(time.time() - t0, 2), step=name, status=arm.get('status', '')[:60],
            **{k: round(ch[k]['measured'], 4) for k in ('joint_gripper_finger_right', 'joint_gripper_finger_left', 'joint_wrist_pitch', 'joint_wrist_roll', 'joint_lift') if k in ch and ch[k]['measured'] is not None},
            ref=ch.get('joint_gripper_finger_right', {}).get('reference'))) + '\n')
out.close()
