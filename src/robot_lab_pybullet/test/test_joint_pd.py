"""Walking-policy PD targets applied in Bullet."""
import json
import math

import numpy as np
import pytest

p = pytest.importorskip('pybullet')
from robot_lab_pybullet.joint_pd import JointPDPlant, fixed_bodies, is_policy_config

# A trunk on two legs in a plane each, and a wheel.
LEG = '''<link name="{n}"><inertial><origin xyz="0 0 -0.1"/><mass value="0.3"/>
<inertia ixx="1e-3" iyy="1e-3" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial>
<collision><origin xyz="0 0 -0.2"/><geometry><sphere radius="0.02"/></geometry></collision></link>
<joint name="{n}_joint" type="{t}"><parent link="base"/><child link="{n}"/><origin xyz="{x} 0 0"/>
<axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="20" velocity="20"/></joint>'''
URDF = '''<robot name="r"><link name="base"><inertial><mass value="5"/>
<inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/></inertial>
<collision><geometry><box size="0.3 0.2 0.05"/></geometry></collision></link>''' + LEG.format(
    n='leg', t='revolute', x=.1) + LEG.format(n='wheel', t='continuous', x=-.1) + '</robot>'
CONFIG = dict(joints=['leg_joint', 'wheel_joint'], mode=['position', 'velocity'], kp=[20., 0.], kd=[.5, .5],
              torque_limit=[15., 15.], default=[.8, 0.])
DT = .002


@pytest.fixture
def robot(tmp_path):
    p.connect(p.DIRECT)
    p.setTimeStep(DT)
    path = tmp_path/'r.urdf'
    path.write_text(URDF)
    yield p.loadURDF(str(path), [0, 0, .5], useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
    p.disconnect()


def joints(plant):
    return np.array([state[:2] for state in p.getJointStates(plant.robot, plant.indices)])


def test_the_joint_follows_its_target_and_the_wheel_its_speed(robot):
    plant = JointPDPlant(p, robot, CONFIG, DT)
    assert joints(plant)[0, 0] == pytest.approx(.8)
    assert plant.command.receive([.3, 4.], 0.)
    for step in range(200):
        plant.step(step*DT)
        p.stepSimulation()
    state = joints(plant)
    assert state[0, 0] == pytest.approx(.3, abs=.02)
    assert state[1, 1] == pytest.approx(4., abs=.1)


def test_gains_sent_with_the_targets_are_used_and_end_with_the_command(robot):
    plant = JointPDPlant(p, robot, CONFIG, DT)
    soft = abs(plant.step(0.)[0])
    assert plant.command.receive([1., 0., 20., 0., .5, .5], 0.)
    one = plant.step(0.)[0]
    assert plant.command.receive([1., 0., 40., 0., .5, .5], 0.)
    assert plant.step(0.)[0] == pytest.approx(2*one, rel=.05)
    assert abs(plant.step(1.)[0]) == pytest.approx(soft, abs=1e-9)  # stale: default pose, own gains


def test_torques_stay_within_the_limits(robot):
    plant = JointPDPlant(p, robot, dict(CONFIG, kp=[5000., 0.]), DT)
    assert plant.command.receive([-2., 0.], 0.)
    assert abs(plant.step(0.)[0]) == 15.


def test_trained_gains_stay_stable_on_a_light_leg_at_200_hz(robot):
    p.setTimeStep(.005)
    plant = JointPDPlant(p, robot, dict(CONFIG, kp=[100., 0.], kd=[5., .5], torque_limit=[1e4, 1e4]), .005)
    for step in range(400):
        plant.command.receive([.3, 0.], step*.005)
        plant.step(step*.005)
        p.stepSimulation()
    assert np.all(np.abs(joints(plant)[:, 1]) < .01)


@pytest.mark.parametrize('slope', [0., 20.])
def test_the_robot_is_put_on_the_floor_not_in_it(robot, slope):
    floor = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[5, 5, .1]), -1, [0, 0, -.3],
                              p.getQuaternionFromEuler([0, math.radians(slope), 0]))
    plant = JointPDPlant(p, robot, CONFIG, DT)
    bodies = fixed_bodies(p, robot)
    assert bodies == [floor]
    assert plant.land(bodies) > .1
    assert 0 < min(point[8] for point in p.getClosestPoints(robot, floor, 1.)) < .005


def test_only_undeclared_surfaces_get_the_trained_grip(robot):
    shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[.1, .1, .1])
    floor, ice = (p.createMultiBody(0, shape, -1, [x, 0, 0]) for x in (3, 4))
    parcel = p.createMultiBody(1., shape, -1, [5, 0, 0])
    p.changeDynamics(ice, -1, lateralFriction=.1)
    JointPDPlant(p, robot, CONFIG, DT).grip(fixed_bodies(p, robot))
    assert [p.getDynamicsInfo(body, -1)[1] for body in (floor, ice, parcel)] == [1., .1, .5]
    assert p.getDynamicsInfo(robot, 0)[1] == 1.


def test_a_walking_config_is_told_from_a_gait_config():
    assert is_policy_config(json.dumps(dict(CONFIG, topic='/legged_policy/joint_targets')))
    assert not is_policy_config(json.dumps(dict(CONFIG, topic='/gait/joint_targets')))
    assert not is_policy_config('')


def test_a_joint_the_model_lacks_is_refused(robot):
    with pytest.raises(ValueError, match='nothere'):
        JointPDPlant(p, robot, dict(CONFIG, joints=['leg_joint', 'nothere']), DT)
