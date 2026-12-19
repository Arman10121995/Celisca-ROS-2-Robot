"""Which factor tips the Stretch in PyBullet: wheel friction, motor torque, arm servos."""
import math, re, sys, tempfile, json
import pybullet as p
sys.path.insert(0, sys.argv[2])
from robot_lab_utils import stretch_source
from robot_lab_utils.urdf_contact import gazebo_link_friction
from robot_lab_utils.urdf_inertia import bullet_frame_inertials
base_urdf = open(sys.argv[1]).read()
friction = gazebo_link_friction(base_urdf)
urdf = re.sub(r'<gazebo\b.*?</gazebo>', '', bullet_frame_inertials(base_urdf), flags=re.S)
p.connect(p.DIRECT)
tmp = tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False); tmp.write(urdf); tmp.close()

def run(wheel_mu=None, torque=6., hold_arm=True, speed=.1, fixed_arm_force=200., flags=0, path=None, one_wheel=False):
    p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(1/240)
    plane = p.createMultiBody(0, p.createCollisionShape(p.GEOM_PLANE))
    robot = p.loadURDF(path or tmp.name, [0, 0, .006], flags=p.URDF_USE_INERTIA_FROM_FILE|flags)
    index = {p.getJointInfo(robot, i)[1].decode(): i for i in range(p.getNumJoints(robot))}
    links = {p.getJointInfo(robot, i)[12].decode(): i for i in range(p.getNumJoints(robot))}
    p.changeDynamics(robot, links['caster_link'], lateralFriction=0.)
    wheels = [index[n] for n in stretch_source.WHEELS]
    if wheel_mu is not None:
        for w in wheels: p.changeDynamics(robot, w, lateralFriction=wheel_mu)
    home = dict(stretch_source.HOME)
    for f in stretch_source.TELESCOPE[1:]: home[f] = 0.
    home['joint_gripper_finger_left'] = 0.
    for i in range(p.getNumJoints(robot)):
        if i in wheels: continue
        name = p.getJointInfo(robot, i)[1].decode()
        if p.getJointInfo(robot, i)[2] in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC):
            p.resetJointState(robot, i, home.get(name, 0.))
            if hold_arm:
                p.setJointMotorControl2(robot, i, p.POSITION_CONTROL, targetPosition=home.get(name, 0.), force=fixed_arm_force)
            else:
                p.setJointMotorControl2(robot, i, p.VELOCITY_CONTROL, targetVelocity=0, force=0)
    for w in wheels: p.setJointMotorControl2(robot, w, p.VELOCITY_CONTROL, targetVelocity=0, force=torque)
    for _ in range(480): p.stepSimulation()
    def frame():
        pos, orn = p.getBasePositionAndOrientation(robot)
        pos, orn = p.multiplyTransforms(pos, orn, *p.invertTransform(*p.getDynamicsInfo(robot, -1)[3:5]))
        return pos, p.getEulerFromQuaternion(orn)
    x0 = frame()[0][0]; pmax = 0.
    for step in range(240*3):
        omega = min(speed, .2*step/240)/stretch_source.WHEEL_RADIUS
        for w in (wheels[:1] if one_wheel else wheels): p.setJointMotorControl2(robot, w, p.VELOCITY_CONTROL, targetVelocity=omega, force=torque)
        p.stepSimulation(); pmax = max(pmax, abs(math.degrees(frame()[1][1])))
    pos, rpy = frame()
    return dict(dx=round(pos[0]-x0, 3), expected=round(speed*(3-speed/.2/2), 3), max_pitch=round(pmax, 1),
                wheel_mu=p.getDynamicsInfo(robot, wheels[0])[1])

sphere = tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False)
sphere.write(re.sub(r'<cylinder radius="0.0508" length="0.025"\s*/>', '<sphere radius="0.0508"/>', urdf)); sphere.close()
print('spheres replaced', open(sphere.name).read().count('<sphere radius="0.0508"'))
for label, kwargs in [('default', {}), ('implicit_cylinder', dict(flags=p.URDF_USE_IMPLICIT_CYLINDER)),
                      ('sphere_wheels', dict(path=sphere.name)), ('one_wheel', dict(one_wheel=True)),
                      ('implicit_slow', dict(flags=p.URDF_USE_IMPLICIT_CYLINDER, speed=.05))]:
    print(label, json.dumps(run(**kwargs)), flush=True)
