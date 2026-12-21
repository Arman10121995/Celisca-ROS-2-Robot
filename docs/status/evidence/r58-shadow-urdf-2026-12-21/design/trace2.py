"""Step a close with the harness's motor rule and log any joint beyond its bounds, with contacts."""
import json, sys, math
import pybullet as p
import design, tripod
from robot_lab_utils.urdf_articulation import URDFArticulation
FING = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1'); THUMB = ('THJ5','THJ4','THJ3','THJ2','THJ1')
size, gap, cx, cy, sq = .04, .03, .35, .015, .006
q, err = tripod.design_pose(cx, size-2*sq, cy=cy, gap=gap+sq, dz_f=0.)
s = design.load('shadow_bench'); cfg = s['cfg']
q = {k: min(max(float(v), cfg['joints'][k]['lower']), cfg['joints'][k]['upper']) for k, v in q.items()}
p.resetSimulation(); p.setGravity(0,0,-9.81); dt=1/240.; p.setTimeStep(dt)
r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
names = {i: p.getJointInfo(r, i)[12].decode() for i in range(p.getNumJoints(r))}
for n, v in cfg['home'].items(): p.resetJointState(r, idx[n], v)
p.resetJointState(r, idx['hand_lift'], 0.)
low = .2867; ctop = low-gap; cz = ctop-size/2; ptop = cz-size/2
ped = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[.006, .006, ptop/2]), basePosition=[cx, cy, ptop/2])
c = p.createMultiBody(.1, p.createCollisionShape(p.GEOM_BOX, halfExtents=[size/2]*3), basePosition=[cx, cy, cz])
for i in range(p.getNumJoints(r)): p.changeDynamics(r, i, lateralFriction=1.)
for b in (ped, c): p.changeDynamics(b, -1, lateralFriction=1., frictionAnchor=True)
a = URDFArticulation(cfg, s['desc'], s['path']); a.heartbeat(); t=0
stage = sys.argv[1] if len(sys.argv) > 1 else 'fingers'
targets = {k: q[k] for k in (FING if stage == 'fingers' else THUMB)}
print('targets', {k: round(v, 3) for k, v in targets.items()})
worst = {}
for step in range(int(7.5/dt)):
    a.heartbeat()
    if step == 120: assert a.command(dict(plant_id=a.plant_id, targets=targets)), (a.status, a.fault)
    st = {k: p.getJointState(r, idx[k]) for k in a.joints}
    for k, (pos, vel, *_ ) in st.items():
        spec = cfg['joints'][k]; over = max(spec['lower']-pos, pos-spec['upper'])
        if over > worst.get(k, (0,))[0]: worst[k] = (over, round(step*dt, 2), round(pos, 4), sorted({names[cp[3]]+'/'+('block' if cp[2]==c else 'post' if cp[2]==ped else 'x') for cp in p.getContactPoints(r) if cp[2]!=r}))
    if step % 60 == 0 and stage=='fingers': print(round(step*dt,2), 'THJ4', round(st['THJ4'][0],4), 'v', round(st['THJ4'][1],3), 'tq', round(st['THJ4'][3],3), 'THJ5', round(st['THJ5'][0],3), 'FFJ3', round(st['FFJ3'][0],3))
    out = a.step({k: v[0] for k, v in st.items()}, {k: v[1] for k, v in st.items()}, dt)
    if a.fault: print('FAULT', round(step*dt,2), a.fault); break
    for k, tg in out['position'].items():
        spec = a.joints[k]; f = spec['effort']
        if k in a.grip: f = min(spec['effort'], max(.05*spec['effort'], spec['kp']*abs(tg-st[k][0])))
        p.setJointMotorControl2(r, idx[k], p.POSITION_CONTROL, targetPosition=tg, force=f, maxVelocity=spec['max_velocity'], positionGain=.1, velocityGain=1.)
    p.stepSimulation()
for k, v in sorted(worst.items(), key=lambda kv: -kv[1][0])[:8]: print(k, round(v[0], 4), v[1:])
