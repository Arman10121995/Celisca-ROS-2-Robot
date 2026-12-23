"""MuJoCo Playground joystick-policy adapter conventions (R3.6)."""
import types

import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip('mujoco')
onnxruntime = pytest.importorskip('onnxruntime')

from robot_lab_mujoco import playground_policy as playground  # noqa: E402

ROBOT = """
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint/>
      <geom type="box" size=".1 .1 .1" mass="5"/>
      <site name="imu"/>
      <body pos=".1 0 0"><joint name="head" axis="0 1 0"/><geom type="box" size=".05 .05 .05" mass="1"/></body>
      <body pos="-.1 0 0"><joint name="leg" axis="0 1 0"/><geom type="box" size=".05 .05 .05" mass="1"/></body>
    </body>
  </worldbody>
  <actuator><position name="head" joint="head" kp="20"/><position name="leg" joint="leg" kp="20"/></actuator>
  <sensor><gyro name="gyro" site="imu"/><velocimeter name="local_linvel" site="imu"/></sensor>
</mujoco>"""
GAIT = dict(base_hz=1.5, stands_at_zero_command=True)


class Actor:
    """Records the observations and answers with a constant action."""

    def __init__(self, width):
        self.width, self.seen, self.answer = width, [], np.array([[.5, -1.]], dtype=np.float32)

    def get_inputs(self):
        return [types.SimpleNamespace(shape=[1, self.width])]

    def run(self, outputs, inputs):
        assert outputs == ['continuous_actions']
        self.seen.append(inputs['obs'][0].copy())
        return [self.answer]


@pytest.fixture
def make(tmp_path, monkeypatch):
    def build(width=22, xml=ROBOT, **changes):
        native = tmp_path/'robot.xml'
        native.write_text(xml)
        contract = dict(schema_version=1, controller='playground', robot='test', native_model=str(native),
            checkpoint='unused', resources=[dict(path=str(native), sha256=playground.file_digest(native))],
            joint_names=['head', 'leg'], actuator_names=['head', 'leg'], nominal=[.1, .2],
            observation=['linvel', 'gyro', 'gravity', 'command', 'joint_pos', 'joint_vel', 'action', 'phase'],
            sensors=dict(linvel='local_linvel', gyro='gyro', imu_site='imu'), gait=GAIT, masked_joints=['head'],
            simulation_dt=.002, control_dt=.02, action_scale=.5, command_limits=[1., .5, 1.])
        contract.update(changes)
        path = tmp_path/'locomotion.yaml'
        path.write_text(yaml.safe_dump(contract))
        actor = Actor(width)
        monkeypatch.setattr(onnxruntime, 'InferenceSession', lambda *args, **kwargs: actor)
        model = mujoco.MjModel.from_xml_path(str(native))
        data = mujoco.MjData(model)
        policy = playground.NativePlaygroundPolicy(model, data, path, native)
        data.qpos[policy.qpos] = policy.nominal
        mujoco.mj_forward(model, data)
        return policy, actor
    return build


def step(policy, count):
    for _ in range(count):
        policy.before_step()
        mujoco.mj_step(policy.model, policy.data)
        policy.after_step()


def test_clock_matches_the_sim2sim_scripts():
    phase = np.array([0., np.pi])
    for _ in range(200):
        expected = np.fmod(phase + 2 * np.pi * 1.5 * .02 + np.pi, 2 * np.pi) - np.pi
        phase = playground.advance_phase(phase, 1.5, .02)
        np.testing.assert_allclose(phase, expected)
        assert np.all(np.abs(phase) <= np.pi + 1e-9)
    assert playground.gait_frequency(dict(base_hz=1.5), 1.) == 1.5
    apollo = dict(base_hz=1.25, speed_hz=.5, speed_max=1.5)
    assert [playground.gait_frequency(apollo, speed) for speed in (0., .75, 9.)] == [1.25, 1.5, 1.75]


def test_only_robots_trained_to_stand_see_a_stopped_clock():
    phase = np.array([.3, -2.])
    np.testing.assert_allclose(playground.observed_phase(GAIT, phase, 0.), [-1, -1, 0, 0], atol=1e-12)
    walking = np.concatenate([np.cos(phase), np.sin(phase)])
    np.testing.assert_allclose(playground.observed_phase(GAIT, phase, .1), walking)
    np.testing.assert_allclose(playground.observed_phase(dict(base_hz=1.5), phase, 0.), walking)


def test_the_actor_runs_every_twenty_milliseconds_and_commands_scaled_targets(make):
    policy, actor = make()
    step(policy, 9)
    assert not actor.seen
    np.testing.assert_allclose(policy.data.ctrl, [.1, .2])
    step(policy, 2)
    assert len(actor.seen) == 1
    np.testing.assert_allclose(policy.data.ctrl, [.1 + .5 * .5, .2 - .5])
    step(policy, 10)
    np.testing.assert_allclose(actor.seen[1][16:18], [.5, -1.])


def test_observation_layout_and_masked_joints(make):
    policy, _ = make()
    policy.data.qpos[policy.qpos] += [.3, .4]
    policy.data.qvel[policy.dof] = [5., 6.]
    seen = policy.observe(np.array([.1, .2, .3]))
    np.testing.assert_allclose(seen[6:16], [0, 0, -1, .1, .2, .3, 0, .4, 0, 6.], atol=1e-6)
    command_last = ['linvel', 'gyro', 'gravity', 'joint_pos', 'joint_vel', 'action', 'command']
    quadruped, _ = make(width=18, observation=command_last, gait=None)
    np.testing.assert_allclose(quadruped.observe(np.array([.1, .2, .3]))[-3:], [.1, .2, .3], atol=1e-6)


def test_a_fall_latches_and_leaves_only_the_joint_damping(make):
    policy, actor = make()
    policy.data.qpos[policy.base_q + 3:policy.base_q + 7] = [0, 1, 0, 0]
    policy.before_step()
    assert policy.status == 'safe_stop' and 'Fall' in policy.fault
    np.testing.assert_allclose(policy.data.ctrl, policy.data.qpos[policy.qpos])
    policy.data.qpos[policy.base_q + 3:policy.base_q + 7] = [1, 0, 0, 0]
    step(policy, 20)
    assert policy.fault and not actor.seen
    policy.reset()
    assert not policy.fault and policy.phase[1] == pytest.approx(np.pi)


@pytest.mark.parametrize('changes', [
    dict(observation=['linvel', 'linvel']), dict(gait=None), dict(command_limits=[1., 0., 1.]),
    dict(simulation_dt=.003), dict(actuator_names=['leg', 'head']), dict(joint_names=['head', 'missing']),
    dict(controller='booster')])
def test_a_contract_that_does_not_fit_is_refused(make, changes):
    with pytest.raises(ValueError):
        make(**changes)


def test_other_actuators_or_widths_are_refused(make):
    with pytest.raises(ValueError, match='position actuators'):
        make(xml=ROBOT.replace('<position name="leg" joint="leg" kp="20"/>', '<motor name="leg" joint="leg"/>'))
    with pytest.raises(ValueError, match='observations'):
        make(width=21)
