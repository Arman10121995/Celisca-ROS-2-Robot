"""Which model property lets the Shadow joints wander under 2 Nm position motors?"""
import re, sys, pybullet as p
from pathlib import Path
import design
p.connect(p.DIRECT)
s = design.load('shadow_bench'); dt = 1/240.
base = s['desc']
tipfix = re.sub(r'<inertia ixx="0\.0" ixy="0\.0" ixz="0\.0" iyy="0\.0" iyz="0\.0" izz="0\.0"\s*/>',
                '<inertia ixx="1e-9" ixy="0" ixz="0" iyy="1e-9" iyz="0" izz="1e-9"/>', base)
print('zero-inertia blocks replaced:', base.count('ixx="0.0"'), '->', tipfix.count('ixx="0.0"'))
for variant, desc, flags in (('plain', base, 0), ('tip_inertia', tipfix, 0), ('merge_fixed', base, p.URDF_MERGE_FIXED_LINKS),
                             ('no_file_inertia', base, -1)):
    path = Path('variant.urdf'); path.write_text(desc)
    p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
    f = 0 if flags == -1 else p.URDF_USE_INERTIA_FROM_FILE | flags
    r = p.loadURDF(str(path.resolve()), useFixedBase=True, flags=f)
    idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
    peak = 0.
    for _ in range(int(3/dt)):
        for n, i in idx.items():
            if p.getJointInfo(r, i)[2] == p.JOINT_REVOLUTE:
                p.setJointMotorControl2(r, i, p.POSITION_CONTROL, targetPosition=0., force=2., maxVelocity=.35, positionGain=.1, velocityGain=1.)
        p.stepSimulation()
        peak = max(peak, max(abs(p.getJointState(r, i)[1]) for i in idx.values()))
    print(variant, {n: round(p.getJointState(r, idx[n])[0], 3) for n in ('FFJ2', 'RFJ3', 'RFJ1', 'LFJ2', 'THJ4') if n in idx}, 'peak joint speed', round(peak, 2))
