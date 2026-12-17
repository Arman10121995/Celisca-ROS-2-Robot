#!/usr/bin/env python3
"""V12/P2: record a physical joystick trial in a running simulation driven from the GUI.

The GUI reads the gamepad itself (drive_control.LinuxJoystick, gamepads only) and publishes /key_vel; twist_mux
forwards it to robot_lab_controller/cmd_vel_unstamped. This logs /key_vel, the mux output, /odom/ground_truth and,
for the separate ROS joystick path, /joy and input_joy/cmd_vel_stamped, with monotonic wall times. The operator
types one letter + Enter at each event (README.md):
  e  joystick enabled in the GUI          u  gamepad unplugged while driving
  r  stick released to neutral            s  Space pressed while driving
  c  GUI window closed while driving      d  ROS-path deadman (button 5) released
  any other text is kept as a note
Ctrl-C writes <out>/trial.jsonl and <out>/summary.json. For each event the summary gives the time until the mux
output is zero and until the base has stopped by truth (speed below 0.01 m/s and 0.02 rad/s).
usage: joystick_recorder.py <out-dir>
"""
import json, math, sys, threading, time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from geometry_msgs.msg import TwistStamped, Twist
from nav_msgs.msg import Odometry

EVENTS = dict(e='enable', r='neutral', u='unplug', s='space', c='close', d='deadman')
ZERO, STOPPED_V, STOPPED_W = 1e-3, .01, .02


def moving(row):
    return abs(row['vx']) > ZERO or abs(row['wz']) > ZERO


def summarize(rows):
    gui = [r for r in rows if r['kind'] == 'gui']; mux = [r for r in rows if r['kind'] == 'mux']
    truth = [r for r in rows if r['kind'] == 'truth']; teleop = [r for r in rows if r['kind'] == 'teleop']
    summary = dict(gui_commands=len(gui), gui_moving=sum(map(moving, gui)), joy_messages=sum(r['kind'] == 'joy' for r in rows),
                   ros_teleop_moving=sum(moving(r) for r in rows if r['kind'] == 'teleop'),
                   max_truth_speed=max((r['v'] for r in truth), default=None),
                   max_truth_yaw_rate=max((abs(r['w']) for r in truth), default=None), events=[])
    for note in (r for r in rows if r['kind'] == 'note'):
        t0 = note['wall']
        commanded = any(moving(r) for r in mux if t0-.5 <= r['wall'] <= t0)
        zero = next((r['wall']-t0 for r in mux if r['wall'] >= t0 and not moving(r)), None)
        stopped = next((r['wall']-t0 for r in truth if r['wall'] >= t0 and r['v'] < STOPPED_V and abs(r['w']) < STOPPED_W), None)
        later_motion = [r for r in gui if r['wall'] > t0+1. and moving(r)]
        later_teleop = [r for r in teleop if r['wall'] > t0+1. and moving(r)]
        summary['events'].append(dict(event=EVENTS.get(note['text'], note['text']), moving_before=commanded,
                                      mux_zero_after_s=None if zero is None else round(zero, 3),
                                      base_stopped_after_s=None if stopped is None else round(stopped, 3),
                                      gui_motion_resumed_after_s=round(later_motion[0]['wall']-t0, 3) if later_motion else None,
                                      ros_motion_resumed_after_s=round(later_teleop[0]['wall']-t0, 3) if later_teleop else None))
    return summary


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    rows, lock = [], threading.Lock()
    def log(kind, **data):
        with lock:
            rows.append(dict(wall=time.monotonic(), kind=kind, **data))
    rclpy.init(); node = rclpy.create_node('v12_joystick_recorder')
    node.create_subscription(Twist, '/key_vel', lambda m: log('gui', vx=round(m.linear.x, 3), wz=round(m.angular.z, 3)), 50)
    node.create_subscription(Twist, 'robot_lab_controller/cmd_vel_unstamped',
        lambda m: log('mux', vx=round(m.linear.x, 3), wz=round(m.angular.z, 3)), 50)
    node.create_subscription(Odometry, '/odom/ground_truth',
        lambda m: log('truth', v=round(math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y), 4), w=round(m.twist.twist.angular.z, 4)),
        qos_profile_sensor_data)
    node.create_subscription(Joy, '/joy', lambda m: log('joy', axes=[round(a, 3) for a in m.axes], buttons=list(m.buttons)), 50)
    node.create_subscription(TwistStamped, 'input_joy/cmd_vel_stamped',
        lambda m: log('teleop', vx=round(m.twist.linear.x, 3), wz=round(m.twist.angular.z, 3)), 50)
    def notes():
        for line in sys.stdin:
            tag = line.strip().lower()
            if tag:
                log('note', text=tag); print('recorded:', EVENTS.get(tag, tag), flush=True)
    threading.Thread(target=notes, daemon=True).start()
    print('Recording. At each step of README.md type its letter + Enter (e r u s c); Ctrl-C to finish.', flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    with lock:
        data = list(rows)
    (out/'trial.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in data))
    summary = summarize(data)
    (out/'summary.json').write_text(json.dumps(summary, indent=1)+'\n'); print(json.dumps(summary, indent=1))


if __name__ == '__main__':
    main()
