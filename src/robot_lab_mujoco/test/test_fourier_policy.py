"""Fourier N1 policy adapter conventions (R3.6)."""
import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip('mujoco')
torch = pytest.importorskip('torch')

from robot_lab_mujoco import fourier_policy as fourier  # noqa: E402

ROBOT = """
<mujoco>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint/>
      <geom type="box" size=".1 .1 .1" mass="5"/>
      <site name="imu"/>
      <body pos=".1 0 0"><joint name="leg" axis="0 1 0"/><geom type="box" size=".05 .05 .05" mass="1"/></body>
      <body pos="-.1 0 0"><joint name="arm" axis="0 1 0"/><geom type="box" size=".05 .05 .05" mass="1"/></body>
    </body>
  </worldbody>
  <actuator><motor name="leg_motor" joint="leg"/><motor name="arm_motor" joint="arm"/></actuator>
  <sensor><framequat name="orientation" objtype="site" objname="imu"/><gyro name="angular-velocity" site="imu"/></sensor>
</mujoco>"""


class Actor:
    """Records the stacked observations and answers with a constant action."""

    def __init__(self):
        self.seen, self.answer = [], [[.5]]

    def eval(self):
        return self

    def __call__(self, obs):
        self.seen.append(obs.numpy().copy())
        return torch.tensor(self.answer)


@pytest.fixture
def make(tmp_path, monkeypatch):
    def build(xml=ROBOT, **changes):
        native = tmp_path/'robot.xml'
        native.write_text(xml)
        contract = dict(schema_version=1, controller='fourier', robot='test', native_model=str(native),
            checkpoint='unused', resources=[dict(path=str(native), sha256=fourier.file_digest(native))],
            joint_names=['leg', 'arm'], actuator_names=['leg_motor', 'arm_motor'], nominal=[.1, 0.],
            kps=[20., 10.], kds=[1., .5], effort_limits=[5., .4], action_low=[-1.], action_high=[.8],
            history=3, ang_vel_scale=.25, dof_vel_scale=.1, clip_observations=100., simulation_dt=.01, decimation=2,
            command_limits=[.5, .3, .6])
        contract.update(changes)
        path = tmp_path/'locomotion.yaml'
        path.write_text(yaml.safe_dump(contract))
        actor = Actor()
        monkeypatch.setattr(torch.jit, 'load', lambda *args, **kwargs: actor)
        model = mujoco.MjModel.from_xml_path(str(native))
        data = mujoco.MjData(model)
        policy = fourier.NativeFourierPolicy(model, data, path, native)
        data.qpos[policy.qpos] = policy.nominal
        mujoco.mj_forward(model, data)
        return policy, actor
    return build


def step(policy, count):
    for _ in range(count):
        policy.before_step()
        mujoco.mj_step(policy.model, policy.data)
        policy.after_step()


def test_frame_layout_leaves_the_arms_out(make):
    policy, _ = make()
    policy.data.qpos[policy.qpos] += [.3, .4]
    policy.data.qvel[policy.dof] = [5., 6.]
    policy.action[:] = .7
    frame = policy.observe(np.array([.1, .2, .4]))
    np.testing.assert_allclose(frame, [.1, .2, .1, 0, 0, 0, 0, 0, -1, .3, .5, .7], atol=1e-6)


def test_the_actor_sees_the_newest_frame_last_and_starts_from_zeros(make):
    policy, actor = make()
    step(policy, 4)
    assert [obs.shape for obs in actor.seen] == [(1, 36)] * 2
    first, second = (obs.reshape(3, 12) for obs in actor.seen)
    np.testing.assert_allclose(first[:2], 0)
    assert np.any(first[2])
    np.testing.assert_allclose(second[1], first[2])
    assert first[2, 11] == 0 and second[2, 11] == pytest.approx(.5)


def test_actions_are_clipped_and_move_only_the_policy_joints(make):
    policy, actor = make()
    actor.answer = [[9.]]
    step(policy, 2)
    np.testing.assert_allclose(policy.target, [.9, 0.], atol=1e-6)
    actor.answer = [[-9.]]
    step(policy, 2)
    np.testing.assert_allclose(policy.target, [-.9, 0.], atol=1e-6)


def test_every_joint_gets_a_clipped_pd_torque(make):
    policy, _ = make()
    policy.data.qpos[policy.qpos] += [.1, .2]
    policy.data.qvel[policy.dof] = [.5, 0.]
    policy.before_step()
    np.testing.assert_allclose(policy.data.ctrl, [-2.5, -.4])


@pytest.mark.parametrize('answer', [[[float('nan')]], [[.1, .2]]])
def test_a_bad_action_stops_the_robot(make, answer):
    policy, actor = make()
    actor.answer = answer
    step(policy, 3)
    assert policy.fault and policy.status == 'safe_stop'
    np.testing.assert_allclose(policy.data.ctrl, 0)
    policy.reset()
    assert not policy.fault and not policy.history.any()


@pytest.mark.parametrize('changes', [
    dict(controller='unitree'), dict(actuator_names=['arm_motor', 'leg_motor']), dict(action_low=[1.]),
    dict(history=0), dict(command_limits=[.5, 0., .6]), dict(effort_limits=[5., 0.])])
def test_other_contracts_are_refused(make, changes):
    with pytest.raises(ValueError):
        make(**changes)
