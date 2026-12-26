"""ToddlerBot walking-policy adapter conventions (R3.6)."""
import math
import types

import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip('mujoco')
onnxruntime = pytest.importorskip('onnxruntime')

from robot_lab_mujoco import toddlerbot_policy as toddlerbot  # noqa: E402

ROBOT = """
<mujoco>
  <compiler angle="radian"/>
  <option timestep="0.001" gravity="0 0 0"/>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint/>
      <geom type="box" size=".1 .1 .1" mass="5"/>
      <body pos=".1 0 0"><joint name="neck" axis="0 1 0" range="-2 2" limited="true"/>
        <geom type="box" size=".05 .05 .05" mass="1"/></body>
      <body pos="-.1 0 0"><joint name="leg" axis="0 1 0" range="-.4 .4" limited="true"/>
        <geom type="box" size=".05 .05 .05" mass="1"/></body>
    </body>
  </worldbody>
  <actuator><motor name="neck" joint="neck"/><motor name="leg" joint="leg"/></actuator>
</mujoco>"""
MOTOR = dict(kp=[10., 10.], kd=[.1, .1], tau_max=[2., 2.], speed_max=[10., 10.], tau_at_speed_max=[1., 1.],
             speed_at_tau_max=[2., 2.], tau_brake_max=[3., 3.])
FRAME = 2 + 3 + 2 + 2 + 1 + 3 + 4


class Actor:
    """Records the observations and answers with a rising action."""

    def __init__(self, width):
        self.width, self.seen = width, []

    def get_inputs(self):
        return [types.SimpleNamespace(shape=[1, self.width])]

    def run(self, outputs, inputs):
        assert outputs == ['action']
        self.seen.append(inputs['obs'][0].copy())
        return [np.array([[float(len(self.seen))]], dtype=np.float32)]


@pytest.fixture
def make(tmp_path, monkeypatch):
    def build(width=2 * FRAME, xml=ROBOT, **changes):
        native = tmp_path/'robot.xml'
        native.write_text(xml)
        contract = dict(schema_version=1, controller='toddlerbot', robot='test', native_model=str(native),
            checkpoint='unused', resources=[], joint_names=['neck', 'leg'], actuator_names=['neck', 'leg'],
            nominal=[.1, .2], policy_joints=['leg'], masked_joints=['neck'],
            observation=['phase', 'command', 'motor_pos', 'motor_vel', 'action', 'gyro', 'orientation'],
            velocity_scale=.05, gait=dict(period_s=.72), frame_stack=2, motors=MOTOR, back_drive_ratio=3.,
            action_scale=.1, simulation_dt=.001, control_dt=.02, command_limits=[.1, .05, 1.])
        contract.update(changes)
        path = tmp_path/'locomotion.yaml'
        path.write_text(yaml.safe_dump(contract))
        actor = Actor(width)
        monkeypatch.setattr(onnxruntime, 'InferenceSession', lambda *args, **kwargs: actor)
        model = mujoco.MjModel.from_xml_path(str(native))
        data = mujoco.MjData(model)
        policy = toddlerbot.NativeToddlerBotPolicy(model, data, path, native)
        data.qpos[policy.qpos] = policy.nominal
        mujoco.mj_forward(model, data)
        return policy, actor
    return build


def periods(policy, count):
    for _ in range(count * policy.decimation):
        policy.before_step()
        mujoco.mj_step(policy.model, policy.data)
        policy.after_step()


def torque(position=0., velocity=0., acceleration=0., target=0.):
    motor = {key: np.array(values[:1]) for key, values in MOTOR.items()}
    return float(toddlerbot.servo_torque(motor, 3., *(np.array([value]) for value in
                                                     (position, velocity, acceleration, target)))[0])


def test_the_servo_is_stiffer_when_driven_back():
    assert torque(target=.1, acceleration=1.) == pytest.approx(1.)
    assert torque(target=.1) == pytest.approx(1.)
    assert torque(target=.05, acceleration=-1.) == pytest.approx(1.5)


def test_the_servo_torque_falls_with_speed_and_brakes_with_its_own_limit():
    assert torque(target=5., velocity=.1) == pytest.approx(2.)
    assert torque(target=5., velocity=6.) == pytest.approx(1.5)
    assert torque(target=-5., velocity=-6.) == pytest.approx(-1.5)
    assert torque(target=-5., velocity=6.) == pytest.approx(-3.)
    # Above the rated speed it only brakes.
    assert torque(target=5., velocity=11.) == pytest.approx(-3.)
    assert torque(target=-5., velocity=-11.) == pytest.approx(3.)


@pytest.mark.parametrize('heading', [0., 1., -3.])
def test_the_orientation_has_the_start_heading_removed(heading):
    turned = np.zeros(4)
    mujoco.mju_axisAngle2Quat(turned, np.array([0., 0., 1.]), heading)
    lean = np.array([math.cos(.1), 0., math.sin(.1), 0.])
    both = np.zeros(4)
    mujoco.mju_mulQuat(both, turned, lean)
    np.testing.assert_allclose(toddlerbot.relative_orientation(-both, toddlerbot.heading_of(turned)), lean, atol=1e-9)


def test_an_action_takes_effect_one_period_late_and_is_observed_then(make):
    policy, actor = make()
    periods(policy, 1)
    np.testing.assert_allclose(policy.target, [.1, .2])
    periods(policy, 1)
    np.testing.assert_allclose(policy.target, [.1, .3])
    periods(policy, 2)
    # The third action asks for more than the joint's range allows; the neck never moves.
    np.testing.assert_allclose(policy.target, [.1, .4])
    assert [seen[9] for seen in actor.seen] == [0., 0., 1., 2.]


def test_the_newest_frame_comes_first(make):
    policy, actor = make()
    periods(policy, 3)
    assert not actor.seen[0][FRAME:].any()
    np.testing.assert_array_equal(actor.seen[2][FRAME:], actor.seen[1][:FRAME])
    angle = 2 * math.pi * 2 * .02 / .72
    np.testing.assert_allclose(actor.seen[2][:2], [math.sin(angle), math.cos(angle)], atol=1e-6)


def test_masked_motors_report_their_speed_but_not_their_angle(make):
    policy, _ = make()
    policy.data.qpos[policy.qpos] = [.5, .3]
    policy.data.qvel[policy.dof] = [2., 1.]
    frame = policy.observe(np.zeros(3))[:FRAME]
    np.testing.assert_allclose(frame[5:9], [0., .1, .1, .05], atol=1e-6)


def test_a_mirrored_joint_is_observed_and_driven_the_other_way(make):
    policy, _ = make(joint_signs=[1., -1.], masked_joints=[])
    policy.data.qpos[policy.qpos] = [.5, .3]
    policy.data.qvel[policy.dof] = [2., 1.]
    np.testing.assert_allclose(policy.observe(np.zeros(3))[5:9], [.4, -.1, .1, -.05], atol=1e-6)
    policy, _ = make(joint_signs=[1., -1.])
    periods(policy, 2)
    np.testing.assert_allclose(policy.target, [.1, .1])


def test_a_fault_releases_the_motors(make):
    policy, _ = make()
    policy.receive(.1, 0., 0.)
    periods(policy, 3)
    assert np.any(policy.data.ctrl[policy.actuators] != 0)
    policy.data.qpos[3:7] = [math.cos(.7), math.sin(.7), 0., 0.]
    policy.before_step()
    assert policy.fault and not policy.data.ctrl[policy.actuators].any()


def test_other_models_and_wrong_contracts_are_refused(make):
    with pytest.raises(ValueError, match='original torque actuators'):
        make(xml=ROBOT.replace('<motor name="leg" joint="leg"/>', '<position name="leg" joint="leg" kp="20"/>'))
    with pytest.raises(ValueError, match='expects'):
        make(width=FRAME)
    with pytest.raises(ValueError, match='servo model'):
        make(back_drive_ratio=.5)
    with pytest.raises(ValueError, match='joint sign'):
        make(joint_signs=[1., .5])
