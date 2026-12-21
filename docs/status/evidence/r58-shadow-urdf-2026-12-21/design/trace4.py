"""Full staged close with a block; on fault print the last steps' contacts (link, other, normal force, penetration)."""
import json, sys, collections
import pybullet as p
import design, tripod
from robot_lab_utils.urdf_articulation import URDFArticulation
FING = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1'); THUMB = ('THJ5','THJ4','THJ3','THJ2','THJ1')
size, gap, cx, cy, sq, order = json.loads(sys.argv[1]); rate = float(sys.argv[2]) if len(sys.argv) > 2 else 480.
s = design.load('shadow_bench'); cfg = s['cfg']
q, _ = tripod.design_pose(cx, size-2*sq, cy=cy, gap=gap+sq, dz_f=0.)
q = {k: min(max(round(float(v), 3), cfg['joints'][k]['lower']), cfg['joints'][k]['upper']) for k, v in q.items()}
p.resetSimulation(); dt = 1/rate; p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
import sys as _s; _s.path.insert(0, '/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_pybullet/python')
from robot_lab_pybullet.pybullet_spawner import _cap_joint_damping; _cap_joint_damping(r, dt)   # as the spawner
idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
names = {i: p.getJointInfo(r, i)[12].decode() for i in range(p.getNumJoints(r))}
for n, v in cfg['home'].items(): p.resetJointState(r, idx[n], v)
p.resetJointState(r, idx['hand_lift'], 0.)
ctop = .2867-gap; cz = ctop-size/2; ptop = cz-size/2
ped = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[.006, .006, ptop/2]), basePosition=[cx, cy, ptop/2])
c = p.createMultiBody(.1, p.createCollisionShape(p.GEOM_BOX, halfExtents=[size/2]*3), basePosition=[cx, cy, cz])
p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[2, 2, .05]), basePosition=[0, 0, -.05])
for i in range(p.getNumJoints(r)): p.changeDynamics(r, i, lateralFriction=1.)
for b in (ped, c): p.changeDynamics(b, -1, lateralFriction=1., frictionAnchor=True)
a = URDFArticulation(cfg, s['desc'], s['path']); hist = collections.deque(maxlen=6); t = [0.]
other = {c: 'block', ped: 'post'}
def tick(sec):
    for _ in range(int(sec/dt)):
        a.heartbeat(); st = {k: p.getJointState(r, idx[k]) for k in a.joints}
        hist.append((round(t[0], 4), [(names[cp[3]], other.get(cp[2], 'x'), round(cp[9], 2), round(cp[8]*1000, 2)) for cp in p.getContactPoints(r) if cp[2] != r],
                     {k: round(v[0], 3) for k, v in st.items() if k.startswith(('WR', 'TH', 'LFJ4', 'LFJ5'))}))
        out = a.step({k: v[0] for k, v in st.items()}, {k: v[1] for k, v in st.items()}, dt)
        if a.fault: return a.fault
        for k, tg in out['position'].items():
            sp = a.joints[k]; f = sp['effort']
            if k in a.grip: f = min(sp['effort'], max(.05*sp['effort'], sp['kp']*abs(tg-st[k][0])))
            p.setJointMotorControl2(r, idx[k], p.POSITION_CONTROL, targetPosition=tg, force=f, maxVelocity=sp['max_velocity'], positionGain=.1, velocityGain=1.)
        p.stepSimulation(); t[0] += dt
def cmd(tg, sec):
    a.heartbeat(); a.command(dict(plant_id=a.plant_id, targets=tg)); return tick(sec)
th = {k: q[k] for k in THUMB}; fi = {k: q[k] for k in FING}
stages = [th, fi] if order == 'thumb_first' else [fi, th]
fault = tick(.5) or cmd(stages[0], 6.) or cmd(stages[1], 6.) or cmd({'hand_lift': .05}, 2.)
print('fault', fault, 't', round(t[0], 3))
for h in hist: print(h)
