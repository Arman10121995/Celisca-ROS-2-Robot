import re, sys, tempfile
import numpy as np
import pybullet as p
src = re.sub(r'<gazebo\b.*?</gazebo>', '', open(sys.argv[1]).read(), flags=re.S)
diag = re.sub(r'(i(?:xy|xz|yz))="[^"]*"', r'\1="0"', src)
p.connect(p.DIRECT)
for label, text, flags in (('file inertia', src, p.URDF_USE_INERTIA_FROM_FILE), ('diagonal inertia', diag, p.URDF_USE_INERTIA_FROM_FILE),
                           ('shape inertia', src, 0)):
    tmp = tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False); tmp.write(text); tmp.close()
    p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(1/240)
    plane = p.createMultiBody(0, p.createCollisionShape(p.GEOM_PLANE))
    robot = p.loadURDF(tmp.name, [0, 0, .006], flags=flags)
    index = {p.getJointInfo(robot, i)[1].decode(): i for i in range(p.getNumJoints(robot))}
    links = {p.getJointInfo(robot, i)[12].decode(): i for i in range(p.getNumJoints(robot))}
    p.changeDynamics(robot, links['caster_link'], lateralFriction=0.)
    for _ in range(240): p.stepSimulation()
    x0 = p.getBasePositionAndOrientation(robot)[0]; zmax = 0
    for step in range(720):
        for n in ('joint_left_wheel', 'joint_right_wheel'):
            p.setJointMotorControl2(robot, index[n], p.VELOCITY_CONTROL, targetVelocity=min(3.94, 3.94*step/240), force=6)
        p.stepSimulation(); zmax = max(zmax, p.getBasePositionAndOrientation(robot)[0][2])
    pos = p.getBasePositionAndOrientation(robot)[0]
    print(label, 'dx %.3f (expected 0.5)' % (pos[0]-x0[0]), 'dy %.3f' % (pos[1]-x0[1]), 'z rise max %.3f' % (zmax-x0[2]),
          'base inertia', np.round(p.getDynamicsInfo(robot, -1)[2], 4), 'inertial orn', np.round(p.getDynamicsInfo(robot, -1)[4], 3))
