"""Bare PyBullet check of the Stretch 3 portable URDF: rest contacts, straight drive, turn in place."""
import json
import math
import sys
import tempfile

import pybullet as p

sys.path.insert(0, sys.argv[2])
from robot_lab_utils import stretch_source  # noqa: E402
from robot_lab_utils.urdf_contact import gazebo_link_friction  # noqa: E402
from robot_lab_utils.urdf_inertia import bullet_frame_inertials  # noqa: E402

urdf = open(sys.argv[1]).read()
friction = gazebo_link_friction(urdf)
urdf = bullet_frame_inertials(urdf)
import re  # noqa: E402
urdf = re.sub(r'<gazebo\b.*?</gazebo>', '', urdf, flags=re.S)
tmp = tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False)
tmp.write(urdf)
tmp.close()
p.connect(p.DIRECT)
p.setGravity(0, 0, -9.81)
p.setTimeStep(1/240)
plane = p.createMultiBody(0, p.createCollisionShape(p.GEOM_PLANE))
robot = p.loadURDF(tmp.name, [0, 0, .006], flags=p.URDF_USE_INERTIA_FROM_FILE | (p.URDF_USE_IMPLICIT_CYLINDER if sys.argv[3] == 'implicit' else 0))
index = {p.getJointInfo(robot, i)[1].decode(): i for i in range(p.getNumJoints(robot))}
links = {p.getJointInfo(robot, i)[12].decode(): i for i in range(p.getNumJoints(robot))}
links['base_link'] = -1
for link, mu in friction.items():
    p.changeDynamics(robot, links[link], lateralFriction=mu)
mass = sum(p.getDynamicsInfo(robot, i)[0] for i in range(-1, p.getNumJoints(robot)))
# As the lab spawner does (pybullet_spawner._cap_joint_damping): explicit URDF damping capped at its stability bound.
import numpy as np  # noqa: E402
movable = [i for i in range(p.getNumJoints(robot)) if p.getJointInfo(robot, i)[2] in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC)]
inverse = np.linalg.inv(np.asarray(p.calculateMassMatrix(robot, [p.getJointState(robot, i)[0] for i in movable])))
offset = len(inverse) - len(movable)
capped = {}
for row, joint in enumerate(movable):
    limit = .5/max(inverse[offset+row][offset+row], 1e-12)*240
    if p.getJointInfo(robot, joint)[6] > limit:
        capped[p.getJointInfo(robot, joint)[1].decode()] = (p.getJointInfo(robot, joint)[6], round(limit, 4))
        p.changeDynamics(robot, joint, jointDamping=limit)
home = dict(stretch_source.HOME)
for follower in stretch_source.TELESCOPE[1:]:
    home[follower] = home['joint_arm_l3']
home['joint_gripper_finger_left'] = home['joint_gripper_finger_right']
for name, value in home.items():
    p.resetJointState(robot, index[name], value)
    p.setJointMotorControl2(robot, index[name], p.POSITION_CONTROL, targetPosition=value, force=200)
wheels = [index[n] for n in stretch_source.WHEELS]
for w in wheels:
    p.setJointMotorControl2(robot, w, p.VELOCITY_CONTROL, targetVelocity=0, force=6)


def state():
    # The base link frame, not PyBullet's base inertial frame.
    position, orientation = p.getBasePositionAndOrientation(robot)
    local = p.getDynamicsInfo(robot, -1)[3:5]
    position, orientation = p.multiplyTransforms(position, orientation, *p.invertTransform(*local))
    roll, pitch, yaw = p.getEulerFromQuaternion(orientation)
    return position, roll, pitch, yaw


def contacts():
    names = {v: k for k, v in links.items()}
    found = {}
    for c in p.getContactPoints(robot, plane):
        found.setdefault(names[c[3]], 0.)
        found[names[c[3]]] += c[9]
    return {k: round(v, 1) for k, v in found.items()}


for _ in range(480):
    p.stepSimulation()
position, roll, pitch, yaw = state()
report = dict(mass_kg=round(mass, 3), damping_capped=capped, rest=dict(z=round(position[2], 4), roll_deg=round(math.degrees(roll), 2),
              pitch_deg=round(math.degrees(pitch), 2), contact_normal_N=contacts()))
start = state()
# The drive ramps at max_accel 0.2 m/s^2 (1 s to 0.2 m/s), then holds.
pitch_max = 0.
loads, speeds = {}, []
for step in range(240*5):
    omega = min(.2, .2*step/240)/stretch_source.WHEEL_RADIUS
    for w in wheels:
        p.setJointMotorControl2(robot, w, p.VELOCITY_CONTROL, targetVelocity=omega, force=6)
    p.stepSimulation()
    pitch_max = max(pitch_max, abs(state()[2]))
    if step >= 240:
        for name, value in contacts().items():
            loads[name] = loads.get(name, 0.) + value/(240*4)
        speeds.append([p.getJointState(robot, w)[1]*stretch_source.WHEEL_RADIUS for w in wheels])
end = state()
report['straight_5s'] = dict(dx=round(end[0][0]-start[0][0], 3), dy=round(end[0][1]-start[0][1], 3),
                             yaw_deg=round(math.degrees(end[3]-start[3]), 2), expected_m=0.9, max_pitch_deg=round(math.degrees(pitch_max), 2), mean_load_N={k: round(v, 1) for k, v in loads.items()}, mean_wheel_surface_speed=[round(sum(c)/len(c), 4) for c in zip(*speeds)])
for step in range(480):
    omega = max(0., .2-.2*step/240)/stretch_source.WHEEL_RADIUS
    for w in wheels:
        p.setJointMotorControl2(robot, w, p.VELOCITY_CONTROL, targetVelocity=omega, force=6)
    p.stepSimulation()
start = state()
turn = .5*stretch_source.WHEEL_SEPARATION/2/stretch_source.WHEEL_RADIUS
yaw_total, last = 0., start[3]
for step in range(240*4):
    for w, sign in zip(wheels, (-1, 1)):
        p.setJointMotorControl2(robot, w, p.VELOCITY_CONTROL, targetVelocity=sign*turn*min(1., step/240), force=6)
    p.stepSimulation()
    current = state()[3]
    yaw_total += math.atan2(math.sin(current-last), math.cos(current-last))
    last = current
end = state()
report['turn_4s'] = dict(contact_normal_N=contacts(), yaw_deg=round(math.degrees(yaw_total), 1), expected_deg=round(math.degrees(2.-.25), 1),
                         drift_m=round(math.hypot(end[0][0]-start[0][0], end[0][1]-start[0][1]), 3))
print(json.dumps(report, indent=1))
