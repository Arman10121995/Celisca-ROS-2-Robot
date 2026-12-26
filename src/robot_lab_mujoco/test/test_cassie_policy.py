"""Cassie walking-policy adapter conventions (R3.6)."""
import math

import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip('mujoco')
pytest.importorskip('rclpy')

from robot_lab_mujoco import cassie_policy as cassie  # noqa: E402

ROBOT = """
<mujoco>
  <compiler angle="radian"/>
  <option timestep="0.0005" gravity="0 0 0"/>
  <worldbody>
    <geom type="box" size="5 5 .1" pos="0 0 .15"/>
    <body name="pelvis" pos="0 0 1">
      <freejoint/>
      <geom type="box" size=".1 .1 .1" mass="5"/>
      <body pos="0 0 -.2"><joint name="knee" axis="0 1 0"/>
        <geom type="box" size=".05 .05 .05" mass="1"/>
        <body pos="0 0 -.2"><joint name="shin" axis="0 1 0" stiffness="50"/>
          <geom type="box" size=".05 .05 .05" mass="1"/></body></body>
    </body>
  </worldbody>
  <actuator><motor name="knee" joint="knee" gear="16"/></actuator>
</mujoco>"""
WIDTH = 17 + 2 * 2


@pytest.fixture
def make(tmp_path):
    def build(xml=ROBOT, width=WIDTH, **changes):
        native = tmp_path/'robot.xml'
        native.write_text(xml)
        actor = tmp_path/'actor.npz'
        np.savez(actor, obs_mean=np.zeros(width), obs_std=np.ones(width),
                 **{'actor.0.weight': np.zeros((4, width)), 'actor.0.bias': np.ones(4),
                    'actor.1.weight': np.full((1, 4), .1), 'actor.1.bias': np.array([.1])})
        contract = dict(schema_version=1, controller='cassie', robot='test', native_model=str(native),
            checkpoint=str(actor), resources=[], joint_names=['knee'], actuator_names=['knee'],
            passive_joints=['shin'], nominal=[.2], action_offset=[-.3], kps=[100.], kds=[1.], gears=[16.],
            motor_torque_nm=[12.], motor_no_load_rad_s=[136.], torque_delay_steps=6, gait=dict(length=27, step=1),
            simulation_dt=.0005, decimation=60, command_limits=[1., 0., .4], reverse_limit=.3)
        contract.update(changes)
        path = tmp_path/'locomotion.yaml'
        path.write_text(yaml.safe_dump(contract))
        model = mujoco.MjModel.from_xml_path(str(native))
        data = mujoco.MjData(model)
        policy = cassie.NativeCassiePolicy(model, data, path, native)
        data.qpos[policy.qpos] = policy.nominal
        mujoco.mj_forward(model, data)
        return policy
    return build


def periods(policy, count):
    for _ in range(count * policy.decimation):
        policy.before_step()
        mujoco.mj_step(policy.model, policy.data)
        policy.after_step()


def test_motor_torque_falls_to_zero_at_the_no_load_speed():
    limit, no_load = np.full(5, 10.), 100.
    speeds = np.array([0., 50., -75., 100., 150.])
    assert cassie.motor_torque(np.full(5, 99.), speeds, limit, no_load) == pytest.approx([10, 10, 5, 0, 0])
    assert cassie.motor_torque(np.full(5, -99.), speeds, limit, no_load) == pytest.approx([-10, -10, -5, 0, 0])
    assert cassie.motor_torque(np.array([3.]), np.array([0.]), np.array([10.]), no_load) == pytest.approx([3])


def test_torque_reaches_the_motor_six_steps_later(make):
    policy = make()
    sent = []
    for _ in range(8):
        policy.before_step()
        sent.append(float(policy.data.ctrl[0]))
    # Pose and speed are unchanged without a physics step: 100*(-0.3-0.2)/16.
    assert sent[:6] == [0.] * 6
    assert sent[6:] == pytest.approx([-3.125] * 2)


def test_action_is_added_to_the_fixed_pose_every_sixty_steps(make):
    policy = make()
    periods(policy, 1)
    assert policy.target == pytest.approx([.5 - .3])
    assert policy.phase == 1


def test_gait_clock_restarts_after_its_length(make):
    policy = make(gait=dict(length=2, step=1))
    seen = []
    for _ in range(5):
        periods(policy, 1)
        seen.append(policy.phase)
    assert seen == [1, 2, 0, 1, 2]


def test_observation_order_and_heading_frame(make):
    policy = make()
    data = policy.data
    policy.heading = math.pi / 2
    data.qpos[policy.base_q + 3:policy.base_q + 7] = [math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)]
    data.qpos[policy.passive_q] = .7
    data.qvel[:] = 0
    data.qvel[policy.base_v:policy.base_v + 6] = [0, 2, 3, 4, 5, 6]
    data.qvel[policy.dof], data.qvel[policy.passive_v] = 8, 9
    data.qacc[policy.base_v:policy.base_v + 3] = [0, 1, 0]
    policy.phase = 27 / 4
    obs = policy.observe(.5)
    # The ground is the top of the box at 0.25 m; driving along +y is forward at a 90 degree heading.
    assert obs == pytest.approx([.75, 1, 0, 0, 0, .2, 2, 0, 3, 4, 5, 6, 8, 1, 0, 0, .7, 9, 1, 0, .5], abs=1e-5)


def test_yaw_command_turns_the_desired_heading_and_reverse_is_limited(make):
    policy = make()
    policy.receive(-1., .5, .4)
    assert policy.current_command() == pytest.approx([-.3, 0, .4])
    periods(policy, 10)
    assert policy.heading == pytest.approx(10 * .4 * .03, abs=1e-6)
    assert policy.status == 'policy_active'


def test_desired_heading_starts_at_the_spawn_heading(make):
    policy = make()
    policy.data.qpos[policy.base_q + 3:policy.base_q + 7] = [math.cos(.5), 0, 0, math.sin(.5)]
    periods(policy, 1)
    assert policy.heading == pytest.approx(1., abs=1e-6)


def test_fall_latches_until_reset(make):
    policy = make()
    policy.data.qpos[policy.base_q + 3:policy.base_q + 7] = [math.cos(.6), math.sin(.6), 0, 0]
    policy.before_step()
    assert policy.status == 'safe_stop' and policy.data.ctrl[0] == 0
    assert not policy.receive(.5, 0, 0)
    policy.reset()
    assert not policy.fault and policy.receive(.5, 0, 0)


@pytest.mark.parametrize('changes, message', [
    (dict(gears=[10.]), 'geared torque motors'), (dict(passive_joints=['missing']), 'missing'),
    (dict(command_limits=[1., .1, .4]), 'speed and heading'), (dict(reverse_limit=2.), 'speed and heading'),
    (dict(gait=dict(length=27, step=0)), 'gait clock'), (dict(width=WIDTH + 1), 'dimensions'),
    (dict(controller='unitree'), 'Not a Cassie')])
def test_other_contracts_are_refused(make, changes, message):
    with pytest.raises(ValueError, match=message):
        make(**changes)
