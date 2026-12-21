import pybullet as p
import design
p.connect(p.DIRECT)
s = design.load('shadow_bench')
print('default params', {k: v for k, v in p.getPhysicsEngineParameters().items() if 'Iter' in k or 'solver' in k.lower()})
for rate, iters in ((240, None), (240, 200), (240, 1000), (480, None), (480, 200), (1000, None)):
    dt = 1/rate
    p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
    if iters: p.setPhysicsEngineParameter(numSolverIterations=iters)
    r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
    idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r)) if p.getJointInfo(r, i)[2] == p.JOINT_REVOLUTE}
    for step in range(int(3/dt)):
        for n, i in idx.items():
            p.setJointMotorControl2(r, i, p.POSITION_CONTROL, targetPosition=max(0., p.getJointInfo(r, i)[8]), force=2., maxVelocity=.35, positionGain=.1, velocityGain=1.)
        p.stepSimulation()
    err = {n: round(p.getJointState(r, i)[0]-max(0., p.getJointInfo(r, i)[8]), 3) for n, i in idx.items()}
    print(rate, iters, 'worst', sorted(err.items(), key=lambda kv: -abs(kv[1]))[:3])
    p.setPhysicsEngineParameter(numSolverIterations=50)
