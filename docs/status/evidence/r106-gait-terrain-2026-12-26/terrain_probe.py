"""R10.6: walk, turn both ways and stop on a relief world with the terrain gait on.

One launch per case. The gait is driven through its public topics; only simulator
truth (/odom/ground_truth) is judged. GAIT_EXPECT=refuse is for relief beyond the
model's own terrain_relief_m: there the gait must not arm, or must stop itself
with its reach-envelope reason, and stay upright.
"""
import json, math, os, signal, subprocess, sys, time
from pathlib import Path

import psutil
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

robot, backend, world, output = sys.argv[1:5]
speed, yaw = float(os.environ['GAIT_SPEED']), float(os.environ['GAIT_YAW'])
expect = os.environ.get('GAIT_EXPECT', 'walk')
budget = float(os.environ.get('GAIT_WALL_BUDGET', '600'))
seat = os.environ.get('GAIT_SEAT') == '1'  # lower unloaded feet before Arm, as the gait workload does
# (name, simulated seconds, forward speed, yaw rate); fixed before the first run.
SEGMENTS = [('forward', 40., speed, 0.), ('left', 12., 0., yaw), ('right', 12., 0., -yaw)]
if os.environ.get('GAIT_ORDER'):  # diagnosis only, e.g. 'forward right left'
    SEGMENTS = [{row[0]: row for row in SEGMENTS}[name] for name in os.environ['GAIT_ORDER'].split()]
MIN_SHARE, MAX_TILT, MAX_HELD_DRIFT = .5, .3, .03

root = Path(output)
root.mkdir(parents=True)
log = (root/'plant.log').open('w')
command = ['ros2', 'launch', 'robot_lab_bringup', 'gait_simulator.launch.py', 'robot_model:='+robot,
           'simulator:='+backend, 'map_name:='+world, 'gui:=false', 'rviz:=false']
plant = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, cwd=root, start_new_session=True)
rclpy.init()
node = rclpy.create_node('gait_terrain_probe')
state, truth, samples, done = {}, {}, [], []
operator = 'terrain-probe'


def observe_truth(message):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    turned = truth.get('turned', 0.)+math.remainder(heading-truth.get('yaw', heading), 2*math.pi)
    truth.update(x=p.x, y=p.y, z=p.z, yaw=heading, turned=turned)


node.create_subscription(String, '/gait/state', lambda m: state.update(json.loads(m.data)), 10)
node.create_subscription(Odometry, '/odom/ground_truth', observe_truth, 10)
heartbeat = node.create_publisher(String, '/gait/operator_heartbeat', 10)
control = node.create_publisher(String, '/gait/command', 10)
drive = node.create_publisher(Twist, '/key_vel', 10)


def send(op, **values):
    control.publish(String(data=json.dumps(dict(session_id=state['session_id'], operator_id=operator, op=op, **values))))


def judge(name, begin, duration, vx, wz):
    # Until 2026-12-31 this subtracted the offset, so the hexapod's forward walk was recorded as backwards.
    heading = begin['yaw']+float(state.get('drive_forward_yaw_rad', 0.))
    dx, dy = truth['x']-begin['x'], truth['y']-begin['y']
    along = dx*math.cos(heading)+dy*math.sin(heading)
    turned = truth['turned']-begin['turned']
    share = along/(vx*duration) if vx else turned/(wz*duration)
    return dict(segment=name, seconds=duration, vx=vx, wz=wz, along_m=along,
                across_m=-dx*math.sin(heading)+dy*math.cos(heading), turned_rad=turned,
                share_of_command=share, passed=share >= MIN_SHARE)


phase, reason, passed, held = 'waiting', 'wall budget', False, None
max_tilt = max_ik = max_offset = 0.
recoveries = set()
start = last_sample = time.monotonic()
try:
    while time.monotonic()-start < budget:
        rclpy.spin_once(node, timeout_sec=.015)
        if plant.poll() is not None:
            raise RuntimeError('plant exited')
        if not state or not truth:
            continue
        heartbeat.publish(String(data=json.dumps(dict(session_id=state['session_id'], operator_id=operator))))
        now = state.get('sim_time') or 0.
        if phase != 'waiting':
            max_tilt = max(max_tilt, state.get('tilt_rad') or 0.)
            max_ik = max(max_ik, state.get('max_ik_error_m') or 0.)
            max_offset = max([max_offset]+[abs(v) for v in state['terrain_offsets'].values()])
            recoveries.add((state.get('slip_recovery') or {}).get('reason') or '')
        if time.monotonic()-last_sample > .15:
            last_sample = time.monotonic()
            samples.append(dict(phase=phase, sim=now, tilt=state.get('tilt_rad'), reason=state['reason'],
                                offsets=state['terrain_offsets'], **truth))
        refused = 'envelope' in state['reason']
        if phase == 'waiting':
            if state['ready'] and state.get('operator_id') == operator and now > 1. \
                    and ((state.get('support_fraction') or 0.) >= .5 or seat and now > 3.) \
                    and (state.get('terrain_observation') or state.get('terrain_error')):
                send('terrain', enabled=True)
                phase, asked = 'terrain', now
        elif phase == 'terrain':
            if state.get('terrain_enabled'):
                low = seat and (state.get('support_fraction') or 0.) < .5
                send('seat_feet' if low else 'arm')
                phase, asked = 'seating' if low else 'arming', now
            elif refused or now-asked > 10.:
                raise RuntimeError('terrain mode refused: '+state['reason'])
        elif phase == 'seating':
            if state.get('terrain_stance') == 'settled' and (state.get('support_fraction') or 0.) >= .5:
                send('arm')
                phase, asked = 'arming', now
            elif state.get('terrain_stance') == 'stopped' or state['reason'].startswith('Rejected') or now-asked > 10.:
                raise RuntimeError('seating failed: '+state['reason'])
        elif phase == 'arming':
            if state['enabled']:
                index, begin, begun = 0, dict(truth), now
                phase = 'walking'
            elif refused or now-asked > 10.:
                raise RuntimeError('arming refused: '+state['reason'])
        elif phase == 'walking':
            if not state['enabled']:
                raise RuntimeError('gait stopped in %s: %s' % (SEGMENTS[index][0], state['reason']))
            name, duration, vx, wz = SEGMENTS[index]
            message = Twist()
            message.linear.x, message.angular.z = vx, wz
            drive.publish(message)
            if now-begun >= duration:
                done.append(judge(name, begin, now-begun, vx, wz))
                index, begin, begun = index+1, dict(truth), now
                if index == len(SEGMENTS):
                    send('stop')
                    phase = 'stopping'
        elif phase == 'stopping' and now-begun > 1.:
            begin, phase = dict(truth), 'holding'
        elif phase == 'holding' and now-begun > 4.:
            held = math.hypot(truth['x']-begin['x'], truth['y']-begin['y'])
            reason = 'completed'
            passed = (expect == 'walk' and not state['enabled'] and all(row['passed'] for row in done)
                      and max_tilt < MAX_TILT and held < MAX_HELD_DRIFT)
            break
except (Exception, KeyboardInterrupt) as error:
    reason = type(error).__name__+': '+str(error)
    passed = expect == 'refuse' and 'envelope' in reason and (state.get('tilt_rad') or 0.) < MAX_TILT
finally:
    if state and rclpy.ok():
        send('stop')
        rclpy.spin_once(node, timeout_sec=.1)
    result = dict(robot=robot, simulator=backend, world=world, expect=expect, passed=passed, reason=reason, phase=phase,
                  segments=done, held_drift_m=held, max_tilt_rad=max_tilt, max_ik_error_m=max_ik, max_terrain_offset_m=max_offset,
                  recoveries=sorted(recoveries-{''}), wall_seconds=round(time.monotonic()-start, 1),
                  limits=dict(min_share=MIN_SHARE, max_tilt_rad=MAX_TILT, max_held_drift_m=MAX_HELD_DRIFT), command=command)
    (root/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    (root/'trace.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in samples))
    print(json.dumps(result), flush=True)
    children = psutil.Process(plant.pid).children(recursive=True) if plant.poll() is None else []
    if plant.poll() is None:
        os.killpg(plant.pid, signal.SIGINT)
        try:
            plant.wait(timeout=15.)
        except subprocess.TimeoutExpired:
            os.killpg(plant.pid, signal.SIGKILL)
    for child in children:
        try:
            if child.is_running():
                child.kill()
        except psutil.NoSuchProcess:
            pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    log.close()
sys.exit(0 if passed else 1)
