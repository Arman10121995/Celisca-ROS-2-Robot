"""No block: hold Home, close a pose, lift up and down; report the worst bound excursion per joint and when."""
import json, os, sys, math
import pybullet as p
import design
from robot_lab_utils.urdf_articulation import URDFArticulation
rate = float(sys.argv[1]); dt = 1/rate
minI = float(sys.argv[2]) if len(sys.argv) > 2 else 0.
s = design.load('shadow_bench'); cfg = s['cfg']
p.connect(p.DIRECT); p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
import sys as _s; _s.path.insert(0, '/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_pybullet/python')
from robot_lab_pybullet.pybullet_spawner import _cap_joint_damping; _cap_joint_damping(r, dt)
idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
if minI:
    for i in range(p.getNumJoints(r)):
        d = p.getDynamicsInfo(r, i)
        if d[0] > 0: p.changeDynamics(r, i, localInertiaDiagonal=[max(minI, v) for v in d[2]])
for n, v in cfg['home'].items(): p.resetJointState(r, idx[n], v)
p.resetJointState(r, idx['hand_lift'], 0.)
a = URDFArticulation(cfg, s['desc'], s['path']); t = [0.]; worst = {}
def tick(sec):
    for _ in range(int(sec/dt)):
        a.heartbeat(); st = {k: p.getJointState(r, idx[k]) for k in a.joints}
        for k, v in st.items():
            sp = cfg['joints'][k]; over = max(sp['lower']-v[0], v[0]-sp['upper'])
            if over > worst.get(k, (0,))[0]: worst[k] = (round(over, 4), round(t[0], 2))
        out = a.step({k: v[0] for k, v in st.items()}, {k: v[1] for k, v in st.items()}, dt)
        if a.fault: return a.fault
        if int(t[0]/dt) % int(.5/dt) == 0: print('t', round(t[0],2), 'RFJ1', round(st['RFJ1'][0],4), 'v', round(st['RFJ1'][1],3), 'tgt', round(out['position'].get('RFJ1', float('nan')),4), 'FFJ2', round(st['FFJ2'][0],4), 'tgt', round(out['position'].get('FFJ2', float('nan')),4), 'n', len(out['position']), a.status)
        for k, tg in out['position'].items():
            sp = a.joints[k]; f = sp['effort']
            if k in a.grip: f = min(sp['effort'], max(.05*sp['effort'], sp['kp']*abs(tg-st[k][0])))
            p.setJointMotorControl2(r, idx[k], p.POSITION_CONTROL, targetPosition=tg, force=f, maxVelocity=sp['max_velocity'], positionGain=.1, velocityGain=1.)
        p.stepSimulation(); t[0] += dt
def cmd(tg, sec):
    a.heartbeat(); a.command(dict(plant_id=a.plant_id, targets=tg)); return tick(sec)
fault = tick(10.)

print(rate, fault, {k: round(p.getJointState(r, idx[k])[0], 3) for k in a.joints if k[:2] in ("RF","LF","FF")})
