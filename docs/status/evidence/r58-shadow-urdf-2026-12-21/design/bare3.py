"""Hold every revolute joint at max(lower+off, 0) with 2 Nm motors: does an off-the-stop home hold?"""
import pybullet as p
import design
p.connect(p.DIRECT)
s = design.load('shadow_bench'); dt = 1/240.
for off in (0., .02, .05, .1):
    p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
    r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
    idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r)) if p.getJointInfo(r, i)[2] == p.JOINT_REVOLUTE}
    tg = {n: max(p.getJointInfo(r, i)[8]+off, 0.) for n, i in idx.items()}
    for n, i in idx.items(): p.resetJointState(r, i, tg[n])
    for _ in range(int(3/dt)):
        for n, i in idx.items():
            p.setJointMotorControl2(r, i, p.POSITION_CONTROL, targetPosition=tg[n], force=2., maxVelocity=.35, positionGain=.1, velocityGain=1.)
        p.stepSimulation()
    err = {n: round(p.getJointState(r, i)[0]-tg[n], 3) for n, i in idx.items()}
    print(off, 'worst', sorted(err.items(), key=lambda kv: -abs(kv[1]))[:4])
