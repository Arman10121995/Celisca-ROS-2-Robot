#!/usr/bin/env python3
"""Measure unloaded F100 travel through the keyboard mux in Harmonic Display.

Run with scripts/run_with_launch.py and the mobile_fetch_lab_f100 workcell.
The motion schedule uses simulation time from independent chassis odometry.
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from robot_lab_utils.myagv_pro import ROLES


WHEELS = tuple(ROLES[corner] + '_joint' for corner in
               ('front_left', 'front_right', 'rear_left', 'rear_right'))


def wheel_travel(samples):
    """Compare measured hub rotation to chassis travel without scoring encoders."""
    if not samples or samples[0][0] > 2. or samples[-1][0] < 12.:
        return {'error': 'Incomplete wheel feedback'}
    if any(not 0 < b[0] - a[0] <= .15 for a, b in zip(samples, samples[1:])):
        return {'error': 'Discontinuous wheel feedback'}
    result = {'joints': WHEELS, 'radius_m': .0762}
    for phase, start, end in (('forward', 2., 7.), ('strafe', 7., 12.)):
        # Sum small increments so a continuous joint wrapping at pi does
        # not look like the hub reversed direction.
        rows = [angles for t, angles in samples if start <= t < end]
        turns = [sum(math.remainder(b-a, math.tau) for a, b in zip(axis, axis[1:]))
                 for axis in zip(*rows)]
        fl, fr, rl, rr = turns
        result[phase] = dict(rotation_rad=turns,
                             ideal_x_m=result['radius_m'] * sum(turns) / 4.,
                             ideal_y_m=result['radius_m'] * (-fl + fr + rl - rr) / 4.)
    return result


def summarize(trace):
    """Samples are elapsed seconds, chassis XYZ and block XYZ."""
    if not trace or trace[0][0] != 0. or trace[-1][0] < 13.:
        raise ValueError('Incomplete 13 s drive trace')
    if any(not 0 < b[0] - a[0] <= .15 for a, b in zip(trace, trace[1:])):
        raise ValueError('Missing or out-of-order chassis feedback')
    if not all(len(p) == 3 and all(map(math.isfinite, p)) for _, *poses in trace for p in poses):
        raise ValueError('Invalid odometry')

    def at(t):
        return min(trace, key=lambda row: abs(t - row[0]))[1]

    before, forward, release, stop, final = map(at, (2., 7., 11., 12., 13.))
    travel = forward[0] - before[0]
    at_release = release[1] - forward[1]
    lateral = stop[1] - forward[1]
    drift = math.dist(stop[:2], final[:2])
    block_motion = max(math.dist(trace[0][2], row[2]) for row in trace)
    return dict(forward_x_m=travel, lateral_at_release_m=at_release,
                lateral_y_m=lateral, strafe_x_drift_m=stop[0]-forward[0],
                halt_drift_m=drift, max_block_displacement_m=block_motion,
                passed=travel > .20 and min(at_release, lateral) > .15 and drift < .04 and block_motion < .008)


def turn_result(trace, headings):
    """Measure a quarter turn at the loaded controller's 0.15 rad/s command."""
    if not trace or trace[-1][0] < 27. or len(trace) != len(headings):
        raise ValueError('Incomplete turn trace')
    if not all(map(math.isfinite, headings)):
        raise ValueError('Invalid turn heading')
    yaw = [0.]
    for a, b in zip(headings, headings[1:]):
        yaw.append(yaw[-1] + math.remainder(b-a, math.tau))

    def at(t):
        return min(range(len(trace)), key=lambda i: abs(t - trace[i][0]))

    start, release, stop, final = map(at, (13., 25., 26., 27.))
    angle = yaw[release] - yaw[start]
    drift = math.dist(trace[stop][1][:2], trace[final][1][:2])
    rotation = abs(yaw[final] - yaw[stop])
    target = .15 * 12.
    # Allow equal under- and overshoot. A spinning chassis must fail too.
    return dict(angle_rad=angle, target_rad=target, halt_drift_m=drift, halt_rotation_rad=rotation,
                passed=math.pi/2 <= angle <= 2*target-math.pi/2 and drift < .04 and rotation < .04)


def measure(node):
    chassis, block, arm, trace = {}, {}, {}, []
    wheels, headings = [], []
    pub = node.create_publisher(Twist, '/key_vel', 1)

    def odom(msg):
        stamp = msg.header.stamp
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not .99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01:
            raise ValueError('Invalid odometry orientation')
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        chassis.update(t=stamp.sec + stamp.nanosec * 1e-9, xyz=[p.x, p.y, p.z], yaw=yaw, at=time.monotonic())

    def bodies(msg):
        pose = json.loads(msg.data).get('fetch_block')
        if pose:
            block.update(xyz=pose[:3], at=time.monotonic())

    def articulation(msg):
        state = json.loads(msg.data)
        arm.update(initialized=state.get('initialized'), fault=state.get('fault'), at=time.monotonic())

    def joints(msg):
        if start is None:
            return
        positions = dict(zip(msg.name, msg.position))
        if all(math.isfinite(positions.get(name, math.nan)) for name in WHEELS):
            stamp = msg.header.stamp
            elapsed = stamp.sec + stamp.nanosec * 1e-9 - start
            wheels.append((elapsed, [positions[name] for name in WHEELS]))

    node.create_subscription(JointState, '/joint_states', joints, 10)
    node.create_subscription(Odometry, '/odom/ground_truth', odom, 10)
    node.create_subscription(String, '/simulation/free_bodies', bodies, 10)
    node.create_subscription(String, '/molar/articulation/state', articulation, 10)
    deadline = time.monotonic() + 210.
    start = None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if start is None:
                if not (chassis and block and arm.get('initialized') and pub.get_subscription_count()
                        and 'harmonic_f100_control' in node.get_node_names()):
                    continue
                start = chassis['t']
            if (not arm.get('initialized') or arm.get('fault') or
                    time.monotonic() - min(v['at'] for v in (chassis, block, arm)) > 1.):
                raise ValueError('Missing or faulted simulator feedback')
            elapsed = chassis['t'] - start
            if trace and elapsed < trace[-1][0]:
                raise ValueError('Simulation clock reset')
            if not trace or elapsed > trace[-1][0]:
                trace.append([elapsed, chassis['xyz'], block['xyz']])
                headings.append(chassis['yaw'])
            if elapsed >= 27.:
                result = summarize(trace)
                turn = turn_result(trace, headings)
                result['translation_passed'] = result['passed']
                result['passed'] = result['translation_passed'] and turn['passed']
                return dict(trace=trace, headings_rad=headings, turn=turn, wheels=wheel_travel(wheels), **result)
            msg = Twist()
            if 2. <= elapsed < 6.:
                msg.linear.x = .1
            if 7. <= elapsed < 11.:
                msg.linear.y = .1
            if 13. <= elapsed < 25.:
                msg.angular.z = .15
            pub.publish(msg)
        raise ValueError('Timed out waiting for the F100 workcell or drive feedback')
    except ValueError as exc:
        return dict(passed=False, error=str(exc), trace=trace)
    finally:
        if start is not None and rclpy.ok():
            pub.publish(Twist())


def main():
    rclpy.init()
    node = rclpy.create_node('f100_display_drive_probe')
    try:
        result = measure(node)
        print(json.dumps(result, allow_nan=False))
        return 0 if result['passed'] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
