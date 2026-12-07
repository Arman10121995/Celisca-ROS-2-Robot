"""Isaac flipper servo check on flat ground: command all four flippers to +0.5, then -0.5, read /joint_states."""
import json, os, signal, subprocess, sys, time
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
launch = subprocess.Popen(['ros2', 'launch', 'robot_lab_bringup', 'tracked_simulator.launch.py', 'simulator:=isaac',
                           'robot_model:=lab_tracked_strong_flippers', 'task:=display', 'gui:=false', 'rviz:=false',
                           'map_name:=nav_empty'], stdout=open(out + '/launch.log', 'w'), stderr=subprocess.STDOUT,
                          start_new_session=True)
rclpy.init(); node = rclpy.create_node('flipper_diag')
joints = ['front_left_flipper_j', 'rear_left_flipper_j', 'front_right_flipper_j', 'rear_right_flipper_j']
pubs = {j: node.create_publisher(Float64, '/tracked/flippers/%s/target' % j, 10) for j in joints}
state = {}
node.create_subscription(JointState, '/joint_states', lambda m: state.update(dict(zip(m.name, m.position))), 10)
rows = []
try:
    end = time.monotonic() + 300
    while not state and time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.1)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5: rclpy.spin_once(node, timeout_sec=.05)
    for target in (0.5, -0.5, 0.0):
        t0 = time.monotonic(); last = 0
        while time.monotonic() - t0 < 8:
            for p in pubs.values(): p.publish(Float64(data=target))
            rclpy.spin_once(node, timeout_sec=.05)
            if time.monotonic() - last > .5:
                last = time.monotonic(); rows.append(dict(target=target, angles={j: round(state.get(j, float('nan')), 3) for j in joints}))
finally:
    open(out + '/flippers.jsonl', 'w').write('\n'.join(json.dumps(r) for r in rows) + '\n')
    node.destroy_node(); rclpy.shutdown(); os.kill(launch.pid, signal.SIGINT)
    try: launch.wait(60)
    except Exception: os.killpg(launch.pid, signal.SIGKILL)
