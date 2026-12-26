"""Drive the PR2 through its real spawner on a fake clock (steps are independent of host load).

usage: pr2_probe.py mujoco|pybullet PROFILE WORLD [--check]   one line per phase: base motion, tilt and worst joint error; --check only builds the model"""
import sys, json, math, types, threading, yaml, time as real
import numpy as np
SIM, NAME = sys.argv[1:3]
prof = yaml.safe_load(open('/workspace/molar/robot_lab_runtime/external_assets/installed/robots.yaml'))['robots'][NAME]
import robot_lab_utils.urdf_articulation as ua
class Clock:
    t = 100.
    def monotonic(self): return Clock.t
    def perf_counter(self): return Clock.t
    def __getattr__(self, n): return getattr(real, n)
    def sleep(self, d): Clock.t += d; hook()
clock = Clock(); ua.time = clock
import rclpy
from rclpy.parameter import Parameter
params = {k: v for k, v in dict(model=prof['xacro'], robot_name=NAME, spawn_z=prof['spawn']['z'], gui=False, camera_rate=0.,
    drive_config=json.dumps(prof['drive']), articulation_config=json.dumps(prof['articulation']),
    wheel_radius=prof['drive']['wheel_radius'], wheel_separation=prof['drive']['wheel_separation'],
    laser_link_name=prof['sensor_config']['laser_link_name'], imu_link_name=prof['sensor_config']['imu_link_name'],
    scan_samples=prof['sensor_config']['scan_samples'], scan_range_min=.15).items()}
from geometry_msgs.msg import Twist
state = dict(done=False)
if SIM == 'mujoco':
    import robot_lab_mujoco.mujoco_spawner as mod
    params['world_xml'] = sys.argv[3]
else:
    import robot_lab_pybullet.pybullet_spawner as mod
    params['world_path'] = sys.argv[3]
mod.time = clock
args = ['--ros-args']
rclpy.init(args=None)
cls = mod.MuJoCoSpawner if SIM == 'mujoco' else mod.PyBulletSpawner
import rclpy.node
orig = rclpy.node.Node.__init__
def patched(self, name, **k):
    orig(self, name, parameter_overrides=[Parameter(a, value=b) for a, b in params.items()], automatically_declare_parameters_from_overrides=False, **k)
rclpy.node.Node.__init__ = patched
class NoThread:
    def __init__(self, target=None, **k): self.target = target
    def start(self): state.setdefault('targets', []).append(self.target)
    def join(self, *a): pass
    def is_alive(self): return False
fake = types.SimpleNamespace(**{n: getattr(threading, n) for n in ('Lock', 'RLock', 'Event', 'Condition', 'current_thread')}, Thread=NoThread)
mod.threading = fake
node = cls(); node._watchdog_timeout = 1e9
HOME = prof['articulation']['home']
def pose():
    q = node._born; R = [2*(q[0]*q[2]+q[3]*q[1]), 1-2*(q[0]**2+q[1]**2)]
    yaw = math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2)); tilt = math.acos(min(1, R[1]))
    return node._bpos, yaw, tilt
def arms(lift, roll, elbow, wrist, pan):
    """mirrored arm posture"""
    return {f'{side}_{joint}': sign*value for side, m in (('l', 1), ('r', -1)) for joint, value, sign in (
        ('shoulder_pan_joint', pan, m), ('shoulder_lift_joint', lift, 1), ('upper_arm_roll_joint', roll, m),
        ('elbow_flex_joint', elbow, 1), ('wrist_flex_joint', wrist, 1))}
FOLD, WORK = arms(1.34, 1.36, -1.75, -1.3, 1.3), arms(.4, 0., -1.2, -.8, .6)
def script():
    """yield (label, seconds, (vx, vy, wz), targets)"""
    yield 'settle', 3, (0, 0, 0), None
    yield 'forward .3', 5, (.3, 0, 0), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'back -.2', 5, (-.2, 0, 0), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'left .2', 5, (0, .2, 0), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'diagonal', 5, (.15, -.15, 0), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'turn .4', 5, (0, 0, .4), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'curve', 5, (.2, .05, .2), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'forward, left', 3, (.25, 0, 0), None
    yield '  to the left', 5, (0, .2, 0), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'arms to work', 10, (0, 0, 0), WORK
    yield 'drive arms out', 5, (.2, 0, 0), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'turn arms out', 5, (0, 0, .4), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'torso up', 18, (0, 0, 0), dict(torso_lift_joint=.25)
    yield 'drive high', 5, (.3, 0, 0), None
    yield 'stop', 2, (0, 0, 0), None
    yield 'fold', 18, (0, 0, 0), dict(FOLD, torso_lift_joint=.05)
steps = script(); cur = None; begin = None; peak = 0; start = None
def tick():
    """called once per physics step"""
    global cur, begin, peak, start
    contract = node._articulation.contract
    contract.heartbeat(now=Clock.t)
    p, yaw, tilt = pose(); peak = max(peak, tilt)
    if cur is None or node._sim_t-begin >= cur[1]-1e-9:
        if cur is not None:
            dx, dy = p[0]-start[0][0], p[1]-start[0][1]; c, s = math.cos(start[1]), math.sin(start[1])
            err = max(((abs(contract.measured[n]-contract.targets[n]), n) for n in contract.joints), default=0)
            print('%-15s dx %+.3f dy %+.4f dyaw %+.3f | v %+.4f %+.4f wz %+.4f | tilt %.4f peak %.4f z %+.4f | worst joint %s %.4f%s' % (cur[0], c*dx+s*dy, -s*dx+c*dy,
                math.remainder(yaw-start[1], 2*math.pi), node._blin[0], node._blin[1], node._bang[2], tilt, peak, p[2], err[1], err[0], ' FAULT '+str(contract.fault) if contract.fault else ''), flush=True)
        cur = next(steps, None)
        if cur is None or tilt > 1: raise SystemExit
        begin, peak, start = node._sim_t, 0, (list(p), yaw)
        t = Twist(); t.linear.x, t.linear.y, t.angular.z = map(float, cur[2]); node._twist = t; node._last_cmd_time = Clock.t
        if cur[3]:
            ok = contract.command(dict(plant_id=contract.plant_id, targets=cur[3]), now=Clock.t)
            if not ok: print('refused', contract.status, contract.state().get('status'))
hook = tick if SIM == 'pybullet' else (lambda: None)
node._spawn()
if '--check' in sys.argv: print('spawned', pose()); raise SystemExit
node._last_cmd_time = Clock.t
try:
    if SIM == 'mujoco':
        node._read_physics_state()
        while True:
            node._step_physics(); Clock.t += node._dt; node._sim_t = node._sim_step*node._dt; tick()
            if '-v' in sys.argv and node._sim_step % 240 == 0: print(round(node._sim_t, 1), pose()[2], node._bpos)
    else:
        loops = [t for t in state['targets'] if t.__name__ == '_loop']; loops[0]()
except SystemExit: pass
print('real dt', node._dt)
