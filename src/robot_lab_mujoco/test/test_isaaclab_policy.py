"""Isaac Lab policy adapter conventions (R3.6)."""
import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip('mujoco')

from robot_lab_mujoco import isaaclab_policy as isaaclab  # noqa: E402

ROBOT = """
<mujoco>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint/>
      <inertial pos=".1 0 0" mass="5" diaginertia=".1 .1 .1"/>
      <geom type="box" size=".1 .1 .1"/>
      <body pos=".1 0 0"><joint name="hip" axis="0 1 0"/><geom type="box" size=".05 .05 .05" mass="1"/></body>
      <body pos="-.1 0 0"><joint name="knee" axis="0 1 0"/><geom type="box" size=".05 .05 .05" mass="1"/></body>
    </body>
  </worldbody>
  <actuator>%s</actuator>
</mujoco>"""
MOTORS = '<motor name="knee" joint="knee"/><motor name="hip" joint="hip"/>'
LSTM = dict(effort_nm=80., stall_nm=120., no_load_rad_s=7.5)


def network(rng):
    """Random weights in the layout of the published actuator network."""
    weights = dict(in_scale=np.array([2., .25]), out_scale=np.array([20.]))
    for layer, width in enumerate((2, 8)):
        weights['lstm.weight_ih_l%d' % layer] = rng.normal(size=(32, width))
        weights['lstm.weight_hh_l%d' % layer] = rng.normal(size=(32, 8))
        weights['lstm.bias_ih_l%d' % layer] = rng.normal(size=32)
        weights['lstm.bias_hh_l%d' % layer] = rng.normal(size=32)
    weights['linear.weight'], weights['linear.bias'] = rng.normal(size=(1, 8)), rng.normal(size=1)
    return weights


@pytest.fixture
def make(tmp_path):
    def build(motors=MOTORS, bias=(.5, -1.), **changes):
        native, actor = tmp_path/'robot.xml', tmp_path/'actor.npz'
        native.write_text(ROBOT % motors)
        np.savez(actor, **{'actor.0.weight': np.zeros((len(bias), 18)), 'actor.0.bias': np.array(bias)})
        contract = dict(schema_version=1, controller='isaaclab', robot='test', native_model=str(native),
            checkpoint=str(actor), resources=[dict(path=str(path), sha256=isaaclab.file_digest(path))
                                              for path in (native, actor)],
            joint_names=['hip', 'knee'], actuator_names=['hip', 'knee'], nominal=[.1, -.2], action_scale=.2,
            simulation_dt=.002, decimation=10, command_limits=[1., .5, 1.],
            actuator=dict(kind='table_pd', kps=[60., 60.], kds=[1.5, 1.5], effort_limits=[45., 100.],
                          table_joints=['knee'], torque_table=[[-1., 2.], [0., 4.]]))
        contract.update(changes)
        path = tmp_path/'locomotion.yaml'
        path.write_text(yaml.safe_dump(contract))
        model = mujoco.MjModel.from_xml_path(str(native))
        data = mujoco.MjData(model)
        policy = isaaclab.NativeIsaacLabPolicy(model, data, path, native)
        data.qpos[policy.qpos] = policy.nominal
        mujoco.mj_forward(model, data)
        return policy
    return build


def step(policy, count):
    for _ in range(count):
        policy.before_step()
        mujoco.mj_step(policy.model, policy.data)
        policy.after_step()


def test_observation_is_in_the_base_frame_and_in_joint_order(make):
    policy = make()
    half = np.sqrt(.5)
    policy.data.qpos[3:7] = [half, 0, 0, half]      # facing +y
    policy.data.qvel[:6] = [0, 1, 0, 0, 0, 2]
    policy.data.qpos[policy.qpos] += [.3, .4]
    policy.data.qvel[policy.dof] = [5, 6]
    policy.action[:] = [.7, .8]
    # Yaw rate 2 about a centre of mass .1 m ahead adds .2 m/s sideways.
    np.testing.assert_allclose(policy.observe(np.array([.1, .2, .3])),
                               [1, .2, 0, 0, 0, 2, 0, 0, -1, .1, .2, .3, .3, .4, 5, 6, .7, .8], atol=1e-6)


def test_action_becomes_a_target_every_tenth_step(make):
    policy = make()
    step(policy, 9)
    np.testing.assert_allclose(policy.target, policy.nominal)
    step(policy, 1)
    np.testing.assert_allclose(policy.target, [.1 + .2*.5, -.2 - .2*1.], atol=1e-6)


def test_knee_torque_limit_follows_the_joint_angle(make):
    motor = make().motor
    np.testing.assert_allclose(motor(np.array([9., 9.]), np.array([0., -.5]), np.zeros(2)), [45, 3])
    np.testing.assert_allclose(motor(np.array([.1, -9.]), np.array([0., -9.]), np.array([1., 0.])), [4.5, -2])


def test_actor_matches_torch():
    torch = pytest.importorskip('torch')
    net = torch.nn.Sequential(torch.nn.Linear(5, 7), torch.nn.ELU(), torch.nn.Linear(7, 3)).double()
    actor = isaaclab.Actor({'actor.'+key: value.numpy() for key, value in net.state_dict().items()})
    x = np.random.default_rng(1).normal(size=5)
    np.testing.assert_allclose(actor(x), net(torch.tensor(x)).detach().numpy(), atol=1e-12)


def test_actuator_network_matches_torch_and_keeps_its_state():
    torch = pytest.importorskip('torch')
    rng = np.random.default_rng(2)
    weights = network(rng)
    lstm, linear = torch.nn.LSTM(2, 8, 2, batch_first=True).double(), torch.nn.Linear(8, 1).double()
    lstm.load_state_dict({key[5:]: torch.tensor(value) for key, value in weights.items() if key.startswith('lstm.')})
    linear.load_state_dict({key[7:]: torch.tensor(value) for key, value in weights.items() if key.startswith('linear.')})
    motor = isaaclab.SeriesElasticNetwork(weights, 3, dict(LSTM, effort_nm=1e6, stall_nm=1e9))
    state = None
    for _ in range(4):
        error, velocity = rng.normal(size=3), rng.normal(size=3)
        x = torch.tensor(np.stack([error, velocity], axis=1)*weights['in_scale'])[:, None]
        y, state = lstm(x, state)
        np.testing.assert_allclose(motor(error, None, velocity), 20*linear(y).detach().numpy().ravel(), atol=1e-9)
    assert np.any(motor.h)
    motor.reset()
    assert not np.any(motor.h) and not np.any(motor.c)


def test_dc_motor_limit_shrinks_with_speed():
    weights = network(np.random.default_rng(3))
    weights['linear.weight'][:] = 0
    weights['linear.bias'][:] = 1e3
    motor = isaaclab.SeriesElasticNetwork(weights, 3, LSTM)
    np.testing.assert_allclose(motor(np.zeros(3), None, np.array([0., 5., 7.5])), [80, 40, 0], atol=1e-9)


def test_lost_command_returns_to_zero_and_fall_latches(make):
    policy = make()
    policy.receive(3., 0., 0.)
    np.testing.assert_allclose(policy.current_command(), [1, 0, 0])
    policy.last_command -= 1
    np.testing.assert_allclose(policy.current_command(), 0)
    policy.data.qpos[3:7] = [0, 1, 0, 0]
    step(policy, 1)
    assert policy.fault and not np.any(policy.data.ctrl)
    policy.reset()
    assert not policy.fault


@pytest.mark.parametrize('changes', [
    dict(motors='<position name="knee" joint="knee" kp="9"/><motor name="hip" joint="hip"/>'),
    dict(controller='fourier'), dict(action_scale=0), dict(command_limits=[1, 0, 1]), dict(bias=(1., 2., 3.)),
    dict(actuator=dict(kind='magic'))])
def test_contract_is_checked(make, changes):
    with pytest.raises(ValueError):
        make(**changes)
