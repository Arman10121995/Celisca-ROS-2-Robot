"""Adapter conventions of the policies trained in the lab on native models (R3.6/R12)."""
import types

import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip('mujoco')
onnxruntime = pytest.importorskip('onnxruntime')

from robot_lab_mujoco import lab_policy  # noqa: E402
from robot_lab_mujoco.unitree_policy import file_digest  # noqa: E402

ROBOT = """
<mujoco>
  <option timestep="0.004"/>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint/>
      <geom type="box" size=".1 .1 .1" mass="5"/>
      <site name="lab_imu"/>
      <body pos=".1 0 0"><joint name="hip" axis="0 1 0"/><geom type="box" size=".05 .05 .05" mass="1"/></body>
      <body pos="-.1 0 0"><joint name="knee" axis="0 1 0"/><geom type="box" size=".05 .05 .05" mass="1"/></body>
    </body>
  </worldbody>
  <actuator>
    <general name="hip_pd" joint="hip" gainprm="20" biastype="affine" biasprm="0 -20 -1"/>
    <general name="knee_pd" joint="knee" gainprm="20" biastype="affine" biasprm="0 -20 -1"/>
  </actuator>
  <sensor><velocimeter name="lab_imu_linvel" site="lab_imu"/><gyro name="lab_imu_gyro" site="lab_imu"/></sensor>
</mujoco>"""


class Actor:
    def __init__(self, width):
        self.width, self.seen = width, []

    def get_inputs(self):
        return [types.SimpleNamespace(shape=[None, self.width])]

    def run(self, outputs, inputs):
        assert outputs == ['actions']
        self.seen.append(inputs['obs'][0].copy())
        return [np.array([[.5, -1.]], dtype=np.float32)]


@pytest.fixture
def make(tmp_path, monkeypatch):
    def build(**changes):
        native = tmp_path/'robot.xml'
        native.write_text(ROBOT)
        contract = dict(schema_version=1, controller='lab', robot='test', native_model=str(native),
            checkpoint='unused', resources=[dict(path=str(native), sha256=file_digest(native))],
            joint_names=['hip', 'knee'], actuator_names=['hip_pd', 'knee_pd'], nominal=[.1, .2],
            observation=list(lab_policy.LAYOUT),
            observation_scales=dict(ang_vel=.25, commands=[2., 2., .25], dof_vel=.05),
            sensors=dict(linvel='lab_imu_linvel', gyro='lab_imu_gyro', imu_site='lab_imu'),
            simulation_dt=.004, control_dt=.02, action_scale=.3, command_limits=[1., .5, 1.])
        contract.update(changes)
        path = tmp_path/'locomotion.yaml'
        path.write_text(yaml.safe_dump(contract))
        actor = Actor(15 + 4*bool(contract.get('gait')))
        monkeypatch.setattr(onnxruntime, 'InferenceSession', lambda *args, **kwargs: actor)
        model = mujoco.MjModel.from_xml_path(str(native))
        data = mujoco.MjData(model)
        policy = lab_policy.NativeLabPolicy(model, data, path, native)
        data.qpos[policy.qpos] = policy.nominal
        mujoco.mj_forward(model, data)
        return policy, actor
    return build


def test_the_observation_has_the_trainers_order_and_scales(make):
    policy, _ = make()
    policy.data.qpos[policy.qpos] = [.3, .1]
    policy.data.qvel[policy.dof] = [2., -4.]
    policy.data.qvel[policy.base_v + 3:policy.base_v + 6] = [.4, -.8, 1.2]
    policy.action = np.array([.6, -.7], dtype=np.float32)
    mujoco.mj_forward(policy.model, policy.data)
    np.testing.assert_allclose(policy.observe(np.array([.5, -.2, .8])),
                               [.1, -.2, .3, 0, 0, -1, 1., -.4, .2, .2, -.1, .1, -.2, .6, -.7], atol=1e-6)


def test_targets_change_once_per_control_period(make):
    policy, actor = make()
    for step in range(10):
        policy.before_step()
        expected = policy.nominal if step < 5 else policy.nominal + .3*np.array([.5, -1.])
        np.testing.assert_allclose(policy.data.ctrl[policy.actuators], expected, atol=1e-6)
        mujoco.mj_step(policy.model, policy.data)
        policy.after_step()
    assert len(actor.seen) == 2 and not policy.fault


def test_a_biped_gets_the_trainers_gait_clock_and_can_keep_joints_still(make):
    legged_policy = pytest.importorskip('robot_lab_adapter.legged_policy')
    policy, actor = make(observation=[*lab_policy.LAYOUT, 'phase'], action_scale=[.3, 0.],
                         gait=dict(base_hz=1.5, stands_at_zero_command=True))
    for command in (np.zeros(3), np.array([.4, 0., 0.])):
        policy.command[:] = command
        for clock in (0., 1.):
            policy.phase = np.array([clock, clock - np.pi])
            np.testing.assert_allclose(policy.observe(command)[-4:],
                                       legged_policy.gait_phase(np.array([clock]), command[None])[0], atol=1e-6)
    policy.reset()
    for _ in range(5):
        policy.before_step()
        mujoco.mj_step(policy.model, policy.data)
        policy.after_step()
    np.testing.assert_allclose(policy.target, policy.nominal + [.15, 0.], atol=1e-6)
    assert policy.phase[0] == pytest.approx(2*np.pi*1.5*.02)


def test_contracts_of_other_controllers_and_layouts_are_refused(make):
    with pytest.raises(ValueError, match='Not a lab native locomotion contract'):
        make(controller='playground')
    with pytest.raises(ValueError, match='Unsupported lab observation layout'):
        make(observation=['linvel'])
