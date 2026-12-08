"""R10.7: flipper servo bench on flat ground. The tracked vehicle stands still; the flipper pairs are commanded
to +-0.8 rad in turn (positions order front_left, rear_left, front_right, rear_right), each held 6 s of
simulation and returned to 0. At the end of each hold the measured flipper angles, the hull pitch and
height by truth are recorded. A servo that delivers its effort cap lifts the hull where its pair presses
into the ground; a weak one is back-driven instead. Output: CASE_OUTPUT/result.json."""
import json, math, os, time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from nav_msgs.msg import Odometry
root = Path(os.environ['CASE_OUTPUT']); root.mkdir(parents=True, exist_ok=True)
rclpy.init(); node = rclpy.create_node('flipper_servo_bench')
state, body = {}, {}
def truth(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    body.update(z=p.z, t=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                pitch=math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))),
                roll=math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
node.create_subscription(String, '/tracked/state', lambda m: state.update(json.loads(m.data)), 10)
node.create_subscription(Odometry, '/odom/ground_truth', truth, qos_profile_sensor_data)
flip = node.create_publisher(String, '/tracked/flipper_command', 10)
STEPS = [('rest', [0, 0, 0, 0]), ('rear -0.8', [0, -.8, 0, -.8]), ('rest', [0, 0, 0, 0]),
         ('rear +0.8', [0, .8, 0, .8]), ('rest', [0, 0, 0, 0]), ('front +0.8', [.8, 0, .8, 0]),
         ('rest', [0, 0, 0, 0]), ('front -0.8', [-.8, 0, -.8, 0]), ('rest', [0, 0, 0, 0])]
deadline = time.monotonic() + 300
while time.monotonic() < deadline and not (state.get('ready') and body):
    rclpy.spin_once(node, timeout_sec=.1)
rows = []
for name, target in STEPS:
    t0 = body.get('t', 0.)
    while body.get('t', 0.) - t0 < 6. and time.monotonic() < deadline + 600:
        flip.publish(String(data=json.dumps(dict(session_id=state['session_id'], robot_id=state['robot_id'],
                                                 op='target', positions=target))))
        rclpy.spin_once(node, timeout_sec=.05)
    rows.append(dict(step=name, target=target, measured=(state.get('flippers') or {}).get('positions'),
                     pitch=round(body['pitch'], 4), roll=round(body['roll'], 4), z=round(body['z'], 4)))
    print(json.dumps(rows[-1]), flush=True)
(root / 'result.json').write_text(json.dumps(dict(steps=rows), indent=1))
node.destroy_node(); rclpy.shutdown()
