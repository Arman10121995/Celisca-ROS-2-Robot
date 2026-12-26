"""Move every joint of a fixed-base profile through the real spawner, stepped by hand.

usage: mujoco_move_probe.py mujoco PROFILE WORLD_XML MOUNTED_URDF [LINK,LINK...]
The optional links replace mujoco_base_contact_exclusions. The clock is fake, so
host load does not matter. This is a diagnosis, not a screen."""
import sys, json, math, types, threading, yaml, time as real
import numpy as np
SIM, NAME = sys.argv[1:3]
prof = __import__('robot_lab_utils.installed_assets',fromlist=['x']).installed_profiles('robots')[NAME]
import robot_lab_utils.urdf_articulation as ua
class Clock:
    t = 100.
    def monotonic(self): return Clock.t
    def perf_counter(self): return Clock.t
    def __getattr__(self, n): return getattr(real, n)
    def sleep(self, d): Clock.t += d; hook()
clock = Clock(); ua.time = clock
if len(sys.argv) > 5: prof['articulation']['mujoco_base_contact_exclusions'] = sys.argv[5].split(',')
import rclpy
from rclpy.parameter import Parameter
params = dict(model=sys.argv[4], robot_name=NAME, spawn_z=1.4, gui=False, camera_rate=0., articulation_config=json.dumps(prof['articulation']))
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
node._spawn(); node._last_cmd_time = Clock.t
c = node._articulation.contract
def step(n=1):
    for _ in range(n):
        c.heartbeat(now=Clock.t); node._step_physics(); Clock.t += node._dt
step(round(2/node._dt))
names = [ch['name'] for ch in c.state()['channels'] if ch['mode'] == 'position' and not ch.get('coupled')]
print('dt', node._dt, 'joints', len(names), 'fault', c.fault, 'status', c.status, flush=True)
lim = {ch['name']: ch['limits'] for ch in c.state()['channels']}
home = {n: min(max(c.measured[n], lim[n][0]), lim[n][1]) for n in names}
def contacts():
    m, d = node._model, node._data; o = set()
    for k in range(d.ncon):
        q = d.contact[k]; o.add(tuple(m.body(m.geom_bodyid[g]).name for g in q.geom))
    return sorted(o)[:4]
def move(n, target):
    if not c.command(dict(plant_id=c.plant_id, targets={n: target}), now=Clock.t): return 'REFUSED '+str(c.status)
    t0 = Clock.t; worst = {}
    while Clock.t-t0 < 6:
        step(8)
        for k in names:
            e = abs(c.measured[k]-(home[k] if k != n else c.measured[k])); worst[k] = max(worst.get(k, 0), e)
        if c.fault: break
        if abs(c.measured[n]-target) < .03: step(round(1/node._dt)); break
    o = max(worst, key=worst.get)
    return '%s %.2fs err %.4f other %s %.4f%s' % ('ok' if abs(c.measured[n]-target) < .03 else 'NOT SETTLED', Clock.t-t0, c.measured[n]-target, o, worst[o], ' FAULT '+c.fault+' '+str({k: (round(c.measured[k], 4), lim[k]) for k in names if not lim[k][0]-.01 <= c.measured[k] <= lim[k][1]+.01}) if c.fault else '')
for n in names:
    lo, hi = lim[n]; m = min(.05, .1*(hi-lo)); s = min(.5, .5*(hi-lo)); target = max(lo+m, min(hi-m, home[n]+s))
    a = move(n, target); cc = contacts(); b = move(n, home[n]) if not c.fault else '-'
    print('%-24s %.3f->%.3f | %s | %s | %s' % (n, home[n], target, a, b, cc), flush=True)
    if c.fault: break
