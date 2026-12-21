"""Plain PyBullet position motors at 0 on every hand joint (2 Nm, 0.35 rad/s): does RFJ1 still flex?"""
import sys, pybullet as p
import design
sys.path.insert(0, '/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_pybullet/python')
from robot_lab_pybullet.pybullet_spawner import _cap_joint_damping
p.connect(p.DIRECT)
s = design.load('shadow_bench'); dt = 1/240.
for variant in ('plain', 'cap', 'zero_damping', 'no_maxvel', 'gain1'):
    p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
    r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
    idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
    if variant == 'cap': _cap_joint_damping(r, dt)
    if variant == 'zero_damping':
        for i in range(p.getNumJoints(r)): p.changeDynamics(r, i, jointDamping=0.)
    for _ in range(int(3/dt)):
        for n, i in idx.items():
            if p.getJointInfo(r, i)[2] == p.JOINT_REVOLUTE:
                kw = dict(maxVelocity=.35) if variant != 'no_maxvel' else {}
                p.setJointMotorControl2(r, i, p.POSITION_CONTROL, targetPosition=0., force=2., positionGain=1. if variant == 'gain1' else .1, velocityGain=1., **kw)
        p.stepSimulation()
    print(variant, {n: round(p.getJointState(r, idx[n])[0], 3) for n in ('FFJ2', 'RFJ3', 'RFJ1', 'LFJ2')},
          'damping RFJ1', p.getJointInfo(r, idx['RFJ1'])[6])
