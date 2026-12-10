#!/usr/bin/env python3
"""V12 dry run without a gamepad: stand in for the GUI's /key_vel output (0.2 m/s for 3 s, then the GUI's ramp to
zero after an 'unplug' event at 3 s) and drive joystick_recorder.py through its stdin. usage: dry_run_feed.py <out>"""
import signal, subprocess, sys, time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
here = Path(__file__).resolve().parent
recorder = subprocess.Popen([sys.executable, str(here/'joystick_recorder.py'), sys.argv[1]], stdin=subprocess.PIPE, text=True)
rclpy.init(); node = rclpy.create_node('v12_dry_run_feed'); pub = node.create_publisher(Twist, '/key_vel', 10)
time.sleep(3.)
def send(vx, seconds):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        msg = Twist(); msg.linear.x = vx; pub.publish(msg); rclpy.spin_once(node, timeout_sec=0.); time.sleep(.1)
recorder.stdin.write('e\n'); recorder.stdin.flush()
send(.2, 3.)
recorder.stdin.write('u\n'); recorder.stdin.flush()
for vx in (.15, .1, .05, 0., 0.):  # the GUI's RampDrive brakes to zero and publishes the final zero
    send(vx, .1)
time.sleep(4.)
recorder.send_signal(signal.SIGINT); recorder.wait(30)
