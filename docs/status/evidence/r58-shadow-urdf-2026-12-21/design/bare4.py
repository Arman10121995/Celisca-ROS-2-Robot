import pybullet as p
import design
p.connect(p.DIRECT)
s = design.load('shadow_bench'); dt = 1/240.
for g in (0., -9.81):
    p.resetSimulation(); p.setGravity(0, 0, g); p.setTimeStep(dt)
    r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
    idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r)) if p.getJointInfo(r, i)[2] == p.JOINT_REVOLUTE}
    for step in range(int(2/dt)):
        for n, i in idx.items():
            p.setJointMotorControl2(r, i, p.POSITION_CONTROL, targetPosition=0., force=2., maxVelocity=.35, positionGain=.1, velocityGain=1.)
        p.stepSimulation()
        if step in (1, 10, 100, 479):
            print('g', g, 'step', step, {n: (round(p.getJointState(r, idx[n])[0], 3), round(p.getJointState(r, idx[n])[3], 3)) for n in ('MFJ1', 'MFJ2', 'MFJ3', 'RFJ1')})
