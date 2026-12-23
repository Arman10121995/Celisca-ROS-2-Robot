#!/usr/bin/env python3
"""Finite flight screen of a native MuJoCo quadrotor through the GUI's own input topic.

Takeoff, hover, forward, strafe, turn, publisher loss, descent and landing on
/key_vel. Creates and cleans only its own launch process group; all outputs go
to the declared SSD directory. The pass limits are declared in LIMITS. This is
a controller screen on simulator truth, not a flight certificate.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

LIMITS = dict(speed_ratio=(.8, 1.2), hover_drift_m=.05, cross_track_m=.10, altitude_change_m=.05, climb_m=.3)


def yaw(pose):
    w, x, y, z = pose[3:7]
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def judge(phases, final):
    """Name every declared limit the flight broke."""
    by_name, failed = {phase['name']: phase for phase in phases}, []
    def check(ok, text):
        if not ok:
            failed.append(text)
    low, high = LIMITS['speed_ratio']
    check(by_name['takeoff']['displacement_heading_m'][2] >= LIMITS['climb_m'], 'takeoff climb')
    for name in ('hover', 'publisher_loss'):
        check(math.hypot(*by_name[name]['settled_displacement_m']) <= LIMITS['hover_drift_m'], name+' drift')
    for name, axis in (('forward', 0), ('strafe', 1), ('turn', 3)):
        phase = by_name[name]
        ratio = phase['settled_speed'][axis]/phase['requested'][axis]
        check(low <= ratio <= high, '%s speed ratio %.2f' % (name, ratio))
        check(abs(phase['displacement_heading_m'][2]) <= LIMITS['altitude_change_m'], name+' altitude')
        if axis < 2:
            check(abs(phase['displacement_heading_m'][1-axis]) <= LIMITS['cross_track_m'], name+' cross track')
    check(final['status'] == 'landed', 'landing')
    return failed


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robot', required=True)
    parser.add_argument('--speed', type=float, required=True, help='Forward and lateral speed (m/s)')
    parser.add_argument('--climb', type=float, default=.25, help='Climb and descent speed (m/s)')
    parser.add_argument('--turn', type=float, default=.3, help='Yaw rate (rad/s)')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if output.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Use the mounted SSD')
    command = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'robot_model:='+args.robot,
        'simulator:=mujoco', 'mode:=display', 'map_name:=none', 'enable_native_locomotion:=true', 'gui:=false',
        'start_rviz:=false']
    # name, [vx, vy, vz, yaw rate] or None for a silent publisher, simulated seconds
    plan = [('ground', [0., 0., 0., 0.], 2.), ('takeoff', [0., 0., args.climb, 0.], 4.),
            ('hover', [0., 0., 0., 0.], 8.), ('forward', [args.speed, 0., 0., 0.], 10.),
            ('brake', [0., 0., 0., 0.], 6.), ('strafe', [0., args.speed, 0., 0.], 10.),
            ('brake_strafe', [0., 0., 0., 0.], 6.), ('turn', [0., 0., 0., args.turn], 8.),
            ('publisher_loss', None, 8.), ('land', [0., 0., -args.climb, 0.], 10.)]
    states, phases, error, failed = [], [], '', []
    started = time.monotonic()
    rclpy.init()
    node = rclpy.create_node('native_flight_screen')
    pub = node.create_publisher(Twist, '/key_vel', 1)
    node.create_subscription(String, '/robot_lab/locomotion/state',
                             lambda msg: states.append(json.loads(msg.data)), 50)
    process = None
    try:
        with (output/'launch.log').open('w') as log:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+30.
            while not states and time.monotonic() < deadline and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=.05)
            if not states:
                raise RuntimeError('Native state did not arrive in the startup budget')
            for name, requested, seconds in plan:
                before, first = states[-1], len(states)-1
                wall = time.monotonic()
                while states[-1]['sim_time']-before['sim_time'] < seconds:
                    if process.poll() is not None:
                        raise RuntimeError('Launch exited during '+name)
                    if time.monotonic()-wall > 4*seconds+10:
                        raise RuntimeError('Simulation too slow during '+name)
                    if requested:
                        msg = Twist()
                        msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z = requested
                        pub.publish(msg)
                    rclpy.spin_once(node, timeout_sec=.04)
                    if states[-1]['fault']:
                        raise RuntimeError('Plant/controller fault: '+states[-1]['fault'])
                after = states[-1]
                # The second half of a phase, after the declared acceleration ramp.
                middle = next(s for s in states[first:] if s['sim_time']-before['sim_time'] >= seconds/2)
                def moved(start, end):
                    a, b, h = start['root_pose_truth'], end['root_pose_truth'], yaw(start['root_pose_truth'])
                    dx, dy, dz = (b[i]-a[i] for i in range(3))
                    turned = yaw(b)-h
                    return [math.cos(h)*dx+math.sin(h)*dy, -math.sin(h)*dx+math.cos(h)*dy, dz,
                            math.atan2(math.sin(turned), math.cos(turned))]
                settled, span = moved(middle, after), after['sim_time']-middle['sim_time']
                phases.append(dict(name=name, requested=requested, sim_s=after['sim_time']-before['sim_time'],
                    wall_s=time.monotonic()-wall, displacement_heading_m=moved(before, after)[:3],
                    settled_displacement_m=settled[:3], settled_speed=[value/span for value in settled],
                    height_m=after['root_pose_truth'][2], status=after['status']))
        failed = judge(phases, states[-1])
    except (Exception, KeyboardInterrupt) as exc:
        error = str(exc) or type(exc).__name__
    finally:
        pub.publish(Twist())
        if process and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3.)
        node.destroy_node(); rclpy.shutdown()
        (output/'states.json').write_text(json.dumps(states))
        summary = dict(robot=args.robot, command=command, limits=LIMITS, phases=phases, failed_limits=failed,
            error=error, passed=not error and not failed, state_count=len(states),
            wall_s=time.monotonic()-started, scope='Velocity flight on simulator truth in an empty world')
        (output/'summary.json').write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2))
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
