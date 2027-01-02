"""Legged policy trainer: PPO, ONNX export and the MuJoCo training environment.

The export must reproduce the trained actor (normalisation folded in) when
onnxruntime runs it through the deployment code (legged_policy.LeggedPolicy),
and an exported directory must load as an ordinary policy bound to its robot.
The environment checks build a two-copy Go2 model and step it; they need the
installed robot description packages and are skipped without them.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

torch = pytest.importorskip('torch')

pkg = Path(__file__).resolve().parents[1]
if str(pkg) not in sys.path:
    sys.path.insert(0, str(pkg))

from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract  # noqa: E402
from robot_lab_adapter.legged_training import (  # noqa: E402
    OBSERVATIONS, TASKS, TRAINABLE, _quat_rotate_inverse, build_model_xml, policy_config)
from robot_lab_adapter.ppo import PPO, ActorCritic, export_onnx  # noqa: E402

POLICY_ROOT = pkg / 'policies' / 'rl_sar'


def _trained_model(obs_dim, act_dim, seed=0, critic_extra=0):
    torch.manual_seed(seed)
    model = ActorCritic(obs_dim, act_dim, hidden=(32, 16), critic_extra=critic_extra)
    with torch.no_grad():
        model.norm.update(torch.randn(500, obs_dim) * 3.0 + 1.5)
    return model


def _template(robot):
    if robot == 'berkeley_humanoid_lite_sim':     # generated from the vendored upstream config
        from robot_lab_adapter.bhl_training import write_template
        return write_template()
    from robot_lab_adapter.legged_templates import TEMPLATES, write_template as write_robot_template
    if robot in TEMPLATES:                        # generated from a published open-source config
        return write_robot_template(robot)
    return POLICY_ROOT / TRAINABLE[robot]


def test_trainable_robots_and_their_contracts():
    assert set(TRAINABLE) == {'unitree_a1', 'unitree_b2', 'unitree_go2', 'unitree_go2w', 'unitree_g1_29dof',
                              'berkeley_humanoid_lite_sim', 'asset_anymal', 'menagerie_google_barkour_vb',
                              'menagerie_google_barkour_v0', 'menagerie_robotis_op3',
                              'asset_val_description_valkyrie_sim'}
    for robot, name in TRAINABLE.items():
        contract = PolicyContract.load(_template(robot))
        # A deployed template may now use history (the current Go2 export
        # has six frames). Fresh students export the trainer's history-free
        # layout/order; loading must not rewrite that deployed policy.
        original_history=list(contract.history)
        original_observations=list(contract.observations)
        assert set(contract.observations)==set(OBSERVATIONS) and len(contract.observations)==len(OBSERVATIONS)
        exported=policy_config(contract,robot,'fresh_student')[robot+'/fresh_student']
        assert exported['observations']==OBSERVATIONS
        assert exported['observations_history']==[]
        assert exported['num_observations']==9+3*contract.num_dofs
        assert contract.history==original_history
        assert contract.observations==original_observations
        assert contract.num_observations == 9 + 3 * contract.num_dofs
        if robot == 'unitree_go2w':
            assert contract.num_dofs == 16 and list(contract.wheel_indices) == [12, 13, 14, 15]
        elif robot == 'unitree_g1_29dof':
            assert contract.num_dofs == 29 and not list(contract.wheel_indices)
        elif robot == 'berkeley_humanoid_lite_sim':
            assert contract.num_dofs == 22 and not list(contract.wheel_indices)
        elif robot == 'menagerie_robotis_op3':
            assert contract.num_dofs == 20 and not list(contract.wheel_indices)
        else:
            assert contract.num_dofs == 12 and not list(contract.wheel_indices)
    assert set(TASKS) == {'walk', 'wheeled_walk', 'turn_in_place', 'stand', 'push_recovery', 'get_up', 'get_up_roll', 'humanoid_walk'}
    for task in TASKS.values():
        if task.terminate_on_fall:   # get_up starts fallen and is rewarded for rising instead
            assert task.rewards['termination'] < 0 and task.description and task.only_positive


def test_onnx_export_matches_the_actor_with_normalisation_folded_in(tmp_path):
    ort = pytest.importorskip('onnxruntime')
    model = _trained_model(45, 12)
    path = export_onnx(model, str(tmp_path / 'policy.onnx'))
    session = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
    assert [i.name for i in session.get_inputs()] == ['obs']
    obs = np.random.default_rng(1).normal(size=(7, 45)).astype(np.float32) * 2.0
    exported = session.run(None, {'obs': obs})[0]
    with torch.no_grad():
        expected = model.act(torch.as_tensor(obs), deterministic=True)[0].numpy()
    assert exported.shape == (7, 12)
    np.testing.assert_allclose(exported, expected, rtol=1e-4, atol=1e-5)


DEVICES = ['cpu', pytest.param('cuda', marks=pytest.mark.skipif(
    not torch.cuda.is_available(), reason='needs a CUDA torch (scripts/gpu_torch_env.sh)'))]


@pytest.mark.parametrize('device', DEVICES)
def test_ppo_update_keeps_the_rollout_normaliser_and_returns_finite_stats(device):
    torch.manual_seed(0)
    agent = PPO(6, 2, num_envs=8, steps=5, hidden=(16, 16), epochs=2, minibatches=2, device=device)
    rng = np.random.default_rng(0)
    before = agent.model.norm.mean.clone()
    obs = rng.normal(size=(8, 6)).astype(np.float32)
    for step in range(5):
        actions = agent.act(obs)
        assert actions.shape == (8, 2)
        # The normaliser is frozen during a rollout.
        assert torch.equal(agent.model.norm.mean, before)
        reward = -np.sum(actions ** 2, axis=1)
        done = np.zeros(8, bool)
        done[step] = step == 4
        agent.record(reward, done, np.zeros(8, bool))
        obs = rng.normal(size=(8, 6)).astype(np.float32)
    stats = agent.update(obs)
    assert set(stats) >= {'value_loss', 'surrogate_loss', 'entropy', 'kl', 'learning_rate', 'action_std'}
    assert all(np.isfinite(v) for v in stats.values())
    assert agent.step == 0
    assert not torch.equal(agent.model.norm.mean, before)


def test_quat_rotate_inverse_matches_a_yawed_body():
    yaw = 0.7
    quat = np.array([[np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]])
    body = _quat_rotate_inverse(quat, np.array([[1.0, 0.0, 0.0]]))[0]
    np.testing.assert_allclose(body, [np.cos(yaw), -np.sin(yaw), 0.0], atol=1e-12)


def _export(tmp_path, robot, obs_dim, act_dim=12, critic_extra=0, **settings):
    """A checkpoint shaped like legged_train writes, exported to a policy directory."""
    from robot_lab_adapter.legged_train import export_policy
    model = _trained_model(obs_dim, act_dim, critic_extra=critic_extra)
    run = dict(robot=robot, task='walk', obs_dim=obs_dim, act_dim=act_dim, hidden=[32, 16], name='unit',
               revision='test', **settings)
    checkpoint = tmp_path / 'latest.pt'
    torch.save(dict(model=model.state_dict(), run=run, iteration=3, environment_steps=96), checkpoint)
    return model, export_policy(checkpoint, tmp_path / 'policy')


@pytest.mark.parametrize('robot', sorted(TRAINABLE))
def test_exported_directory_is_an_ordinary_policy_bound_to_its_robot(tmp_path, monkeypatch, robot):
    pytest.importorskip('onnxruntime')
    import robot_lab_adapter.legged_training as training
    monkeypatch.setattr(training, 'template_directory', lambda name: str(_template(name)))
    template = PolicyContract.load(_template(robot))
    obs_dim = 9 + 3 * template.num_dofs
    model, directory = _export(tmp_path, robot, obs_dim, template.num_dofs)
    contract = PolicyContract.load(directory)
    source = json.loads((directory / 'source.json').read_text())
    assert source['profile'] == robot and source['trained_by'] == 'robot_lab_adapter.legged_train'
    assert source['template_policy'] == TRAINABLE[robot]
    import hashlib
    assert source['onnx_sha256'] == hashlib.sha256((directory / 'policy.onnx').read_bytes()).hexdigest()
    assert source['upstream'] == 'robot_lab_adapter.legged_train' and source['revision'] == 'test'
    assert contract.observations == OBSERVATIONS and not contract.history
    assert contract.num_observations == obs_dim
    for field in ('default_dof_pos', 'action_scale', 'rl_kp', 'rl_kd', 'torque_limits'):
        np.testing.assert_allclose(getattr(contract, field), getattr(template, field))
    assert contract.training_joint_names() == template.training_joint_names()
    assert (contract.dt, contract.decimation) == (template.dt, template.decimation)
    # The deployment code runs the exported network on the trained actor's input.
    policy = LeggedPolicy(contract, model_path=str(directory / 'policy.onnx'))
    rng = np.random.default_rng(2)
    names = contract.training_joint_names()
    dofs = contract.num_dofs
    assert list(contract.wheel_indices) == list(template.wheel_indices)
    state = LeggedState(dict(zip(names, contract.default_dof_pos + rng.uniform(-.1, .1, dofs))),
                        dict(zip(names, rng.uniform(-1, 1, dofs))), (0.99, 0.05, -0.05, 0.1), (0.1, -0.2, 0.3))
    command = (0.4, 0.1, -0.2)
    observation = policy.observation(state, command).astype(np.float32)
    policy.reset()
    policy.step(state, command)
    with torch.no_grad():
        expected = model.act(torch.as_tensor(observation[None]), deterministic=True)[0].numpy()[0]
    expected = np.clip(expected, contract.clip_actions_lower, contract.clip_actions_upper)
    np.testing.assert_allclose(policy.actions, expected, rtol=1e-4, atol=1e-5)


def test_policy_config_has_the_trainer_observation_width():
    contract = PolicyContract.load(POLICY_ROOT / 'go2_himloco')
    section = policy_config(contract, 'go2', 'lab_walk_x')
    (key, values), = section.items()
    assert key == 'go2/lab_walk_x'
    assert values['num_observations'] == 9 + 3 * contract.num_dofs == 45
    assert values['observations'] == OBSERVATIONS and values['observations_history'] == []


@pytest.fixture(scope='module')
def go2_env():
    pytest.importorskip('mujoco')
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('robot_lab_robots')
        get_package_share_directory('robot_lab_adapter')
    except Exception:  # noqa: BLE001
        pytest.skip('installed robot_lab packages are needed for the MuJoCo model')
    from robot_lab_adapter.legged_training import LeggedTrainingEnv
    return LeggedTrainingEnv('unitree_go2', 'stand', num_envs=2, seed=0, threads=1, episode_s=2.0)


def test_go2_environment_shapes_feet_and_a_held_default_stance(go2_env):
    env = go2_env
    assert env.num_feet == 4
    assert env.obs_dim == 45 and env.act_dim == 12
    assert 0.2 < env.stand_height < 0.5
    obs = env.reset_all()
    assert obs.shape == (2, 45) and obs.dtype == np.float32
    # Zero actions are the policy contract's default pose under its PD law:
    # the robot must stand, not fall, for a second.
    for _ in range(int(round(1.0 / env.dt))):
        obs, reward, done, info = env.step(np.zeros((2, 12)))
        assert np.all(np.isfinite(obs)) and np.all(np.isfinite(reward))
        assert not np.any(info['fallen'])
        # Clipped at zero until a fall: ending early never pays.
        assert np.all(reward >= 0.0)
    qpos, _ = env._split(env.state)
    assert np.all(qpos[:, 2] > 0.7 * env.stand_height)
    assert set(info['terms']) >= set(TASKS['stand'].rewards)


def test_feet_only_get_the_sticking_contacts_when_asked(go2_env):
    import mujoco
    from robot_lab_adapter.legged_training import LeggedTrainingEnv, Randomization
    pyramidal, elliptic = int(mujoco.mjtCone.mjCONE_PYRAMIDAL), int(mujoco.mjtCone.mjCONE_ELLIPTIC)
    assert all((m.opt.cone, m.opt.impratio) == (pyramidal, 1.) for m in go2_env.models)
    env = LeggedTrainingEnv('unitree_go2', 'stand', num_envs=2, seed=0, threads=1,
                            randomization=Randomization(variants=2), sticking_contacts=True)
    assert len(env.models) == 2
    assert all((m.opt.cone, m.opt.impratio) == (elliptic, 10.) for m in env.models)


def test_episodes_time_out_and_reset(go2_env):
    env = go2_env
    env.reset_all()
    finished = 0
    for _ in range(env.max_steps):
        _, _, done, info = env.step(np.zeros((2, 12)))
        finished += int(done.sum())
    assert finished == 2
    assert np.all(env.episode_step == 0)
    assert len(info['finished_returns']) == 2 and np.all(info['timeout'])


def test_rough_terrain_is_smooth_bounded_and_flat_at_the_spawn():
    from robot_lab_adapter.legged_training import TERRAIN_RESOLUTION_M, rough_terrain_heights
    heights = rough_terrain_heights(seed=4, roughness=0.03)
    assert np.abs(heights).max() == pytest.approx(0.03, rel=1e-6)
    axis = (np.arange(heights.shape[0]) - heights.shape[0] // 2) * TERRAIN_RESOLUTION_M
    within_1m = np.hypot(axis[:, None], axis[None, :]) <= 0.99
    assert np.all(heights[within_1m] == 0.0) and np.any(heights[~within_1m] != 0.0)
    # Neighbouring cells 0.1 m apart differ by far less than the full range.
    assert np.abs(np.diff(heights, axis=0)).max() < 0.03 * TERRAIN_RESOLUTION_M / 0.1 * 0.6
    assert not np.array_equal(heights, rough_terrain_heights(seed=5, roughness=0.03))


def test_slopes_are_smooth_reach_the_asked_grade_and_are_flat_at_the_spawn():
    from robot_lab_adapter.legged_training import (SLOPE_HALF_RELIEF_M, TERRAIN_RESOLUTION_M,
                                                   slopes_terrain_heights)
    heights = slopes_terrain_heights(seed=4, slope_deg=20.0)
    grade = np.hypot(*np.gradient(heights, TERRAIN_RESOLUTION_M))
    assert np.degrees(np.arctan(grade.max())) == pytest.approx(20.0, abs=0.01)
    assert np.mean(grade > np.tan(np.radians(5.0))) > 0.5, 'most of the ground is a slope'
    assert np.abs(heights).max() <= SLOPE_HALF_RELIEF_M
    axis = (np.arange(heights.shape[0]) - heights.shape[0] // 2) * TERRAIN_RESOLUTION_M
    assert np.all(heights[np.hypot(axis[:, None], axis[None, :]) <= 0.99] == 0.0)
    # Hills, not steps: the grade itself changes slowly.
    assert np.abs(np.diff(grade, axis=0)).max() < 0.1


@pytest.fixture(scope='module')
def go2_rough_env():
    pytest.importorskip('mujoco')
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('robot_lab_robots')
    except Exception:  # noqa: BLE001
        pytest.skip('installed robot_lab packages are needed for the MuJoCo model')
    from robot_lab_adapter.legged_training import LeggedTrainingEnv, Randomization
    return LeggedTrainingEnv('unitree_go2', 'walk', num_envs=4, seed=0, threads=1, episode_s=2.0,
                             randomization=Randomization(variants=3), terrain='rough', obs_noise=1.0)


def test_randomised_variants_differ_and_the_heightfield_matches_the_lookup(go2_rough_env):
    import mujoco
    env = go2_rough_env
    assert len(env.models) == 3
    colliding = env.model.geom_contype != 0
    frictions = {round(float(m.geom_friction[colliding][0, 0]), 6) for m in env.models}
    gains = {round(float(m.actuator_gainprm[env.actuator_index[0], 0]), 6) for m in env.models}
    assert len(frictions) == 3 and len(gains) == 3
    for model in env.models:
        assert 0.5 <= model.geom_friction[colliding][0, 0] <= 1.25
    data = mujoco.MjData(env.model)
    mujoco.mj_forward(env.model, data)
    floor = mujoco.mj_name2id(env.model, mujoco.mjtObj.mjOBJ_GEOM, 'training_floor')
    for x, y in ((3.0, 1.0), (-7.3, 4.2), (12.0, -9.0)):
        geom = np.zeros(1, np.int32)
        distance = mujoco.mj_ray(env.model, data, np.array([x, y, 1.0]), np.array([0, 0, -1.0]),
                                 None, 1, -1, geom)
        assert geom[0] == floor
        assert 1.0 - distance == pytest.approx(env.terrain_height(np.array([[x, y]]))[0], abs=0.004)


def test_randomised_rough_env_stands_and_observations_are_noisy(go2_rough_env):
    env = go2_rough_env
    env.reset_all()
    first, second = env.observations(), env.observations()
    assert not np.array_equal(first[:, :3], second[:, :3]), 'ang_vel carries noise'
    assert np.array_equal(first[:, 6:9], second[:, 6:9]), 'commands carry none'
    for _ in range(int(round(1.0 / env.dt))):
        obs, reward, done, info = env.step(np.zeros((4, 12)))
        assert np.all(np.isfinite(obs)) and np.all(np.isfinite(reward))
        assert not np.any(info['fallen'])


def _env(robot, task='stand', **kwargs):
    pytest.importorskip('mujoco')
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('robot_lab_robots')
        get_package_share_directory('robot_lab_adapter')
    except Exception:  # noqa: BLE001
        pytest.skip('installed robot_lab packages are needed for the MuJoCo model')
    from robot_lab_adapter.legged_training import LeggedTrainingEnv
    return LeggedTrainingEnv(robot, task, num_envs=2, seed=0, threads=1, episode_s=2.0, **kwargs)


def test_go2w_wheels_take_velocity_targets_and_the_wheels_are_its_feet():
    env = _env('unitree_go2w')
    assert env.obs_dim == 57 and env.act_dim == 16
    assert list(np.flatnonzero(env.wheels)) == [12, 13, 14, 15]
    assert env.num_feet == 4, 'the four wheels (FOOT_NAME), not the head sphere'
    assert 0.2 < env.stand_height < 0.6
    obs = env.reset_all()
    # Wheel positions are not observed (LeggedPolicy zeroes them).
    np.testing.assert_array_equal(obs[:, 9 + 12:9 + 16], 0.0)
    actions = np.zeros((2, 16))
    actions[:, 12:] = 1.0
    env.actions = actions
    targets = env._targets()
    c = env.contract
    np.testing.assert_allclose(targets[:, 12:], c.action_scale[12:] * np.ones((2, 4)))
    np.testing.assert_allclose(targets[:, :12], np.tile(c.default_dof_pos[:12], (2, 1)))
    # Spinning wheels at rest: torque is kd * (target velocity - velocity) only.
    torque = env._torques(np.tile(c.default_dof_pos, (2, 1)) + 5.0 * env.wheels, np.zeros((2, 16)))
    np.testing.assert_allclose(torque[:, 12:], np.clip(c.rl_kd[12:] * targets[:, 12:], -c.torque_limits[12:],
                                                       c.torque_limits[12:]))
    env.reset_all()
    for _ in range(int(round(1.0 / env.dt))):
        obs, reward, done, info = env.step(np.zeros((2, 16)))
        assert np.all(np.isfinite(obs)) and not np.any(info['fallen'])
    _, qvel = env._split(env.state)
    assert np.all(np.abs(qvel[:, env.qvel_index[12:]]) < 2.0), 'zero wheel action holds the wheels'


def test_wheeled_walk_rewards_tracking_not_steps_and_holds_the_pose_only_without_a_command():
    task = TASKS['wheeled_walk']
    assert 'feet_air_time' not in task.rewards and task.rewards['tracking_lin_vel'] == 3.0
    _env('unitree_go2w')                              # skips without the installed packages
    from robot_lab_adapter.legged_training import LeggedTrainingEnv
    env = LeggedTrainingEnv('unitree_go2w', 'wheeled_walk', num_envs=2, seed=0, threads=1, episode_s=2.0)
    env.reset_all()
    env.commands[:] = [[0.5, 0.0, 0.0], [0.0, 0.0, 0.0]]
    pose = env.contract.default_dof_pos + 0.2 * ~env.wheels
    env.state[:, 1 + env.qpos_index] = pose        # state = [time, qpos, qvel, ...]
    _, terms, _ = env._rewards(np.ones((2, env.num_feet)) * 10.)
    deviation = 0.2 * 12 * -2.0 * env.dt
    assert terms['stand_still_without_cmd'] == pytest.approx(deviation / 2)   # only the zero-command copy pays


@pytest.mark.parametrize('robot', sorted(TRAINABLE))
def test_training_model_has_the_robots_own_meshes(robot):
    """The G1's relative mesh names were not found until 2026-12-24, and it trained with 25 mm boxes."""
    pytest.importorskip('robot_lab_mujoco')
    env = _env(robot)
    assert 'placeholder_box' not in build_model_xml(robot, env.contract)


def test_g1_humanoid_model_has_two_feet_and_its_contract_widths():
    env = _env('unitree_g1_29dof')
    assert env.obs_dim == 96 and env.act_dim == 29 and not env.wheels.any()
    assert env.num_feet == 2, 'the two ankle roll links'
    assert 0.5 < env.stand_height < 1.0
    obs = env.reset_all()
    assert obs.shape == (2, 96) and np.all(np.isfinite(obs))
    obs, reward, done, info = env.step(np.zeros((2, 29)))
    assert np.all(np.isfinite(obs)) and np.all(np.isfinite(reward))


def test_g1_walks_with_unitrees_rewards_and_quiet_arms():
    from robot_lab_adapter.legged_symmetry import mirror_map
    env = _env('unitree_g1_29dof', 'walk')
    assert env.obs_dim == 100 and env.task.gait_hz == 1.25 and env.task.rewards['base_height'] == -10.0
    assert 'feet_air_time' not in env.task.rewards, 'the gait clock sets the step rhythm'
    assert env.arm_joints.sum() == 14 and env.trunk_joints.sum() == 7 and not (env.arm_joints & env.trunk_joints).any()
    mirror_map(env)   # raises for a robot that is not symmetric


def test_actuation_delay_holds_the_previous_targets_for_its_substeps():
    env = _env('unitree_go2', latency_s=0.010)
    c = env.contract
    assert env.max_latency_substeps == 2 == int(round(0.010 / c.dt))
    env.reset_all()
    assert set(np.unique(env.latency)) <= {0, 1, 2}
    env.latency[:] = (0, 2)
    captured = {}
    from mujoco import rollout
    original = rollout.rollout

    def spy(models, data, state, control, **kwargs):
        captured['control'] = control.copy()
        return original(models, data, state, control, **kwargs)
    rollout.rollout = spy
    try:
        actions = np.full((2, 12), 0.5)
        env.step(actions)
    finally:
        rollout.rollout = original
    control = captured['control'][:, :, env.actuator_index]
    new = c.default_dof_pos + 0.5 * c.action_scale
    np.testing.assert_allclose(control[0], np.tile(new, (c.decimation, 1)))
    # The delayed copy applies the reset (default) targets for two substeps.
    np.testing.assert_allclose(control[1, :2], np.tile(c.default_dof_pos, (2, 1)))
    np.testing.assert_allclose(control[1, 2:], np.tile(new, (c.decimation - 2, 1)))
    np.testing.assert_allclose(env.last_targets, np.tile(new, (2, 1)))


def test_upright_rate_is_minus_the_rate_of_body_gravity_z():
    from scipy.spatial.transform import Rotation
    from robot_lab_adapter.legged_training import upright_rate
    rng = np.random.default_rng(4)
    for _ in range(20):
        rotation = Rotation.from_quat(rng.normal(size=4))
        omega = rng.normal(size=3)                       # body-frame angular velocity
        gravity = rotation.inv().apply([0., 0., -1.])
        dt = 1e-6
        later = (rotation * Rotation.from_rotvec(omega * dt)).inv().apply([0., 0., -1.])
        rate = upright_rate(omega[None], gravity[None])[0]
        assert rate == pytest.approx(-(later[2] - gravity[2]) / dt, rel=1e-3, abs=1e-6)


def test_humanoid_walk_biped_terms_on_the_bhl_model():
    _env('unitree_go2')                               # skips without the installed packages
    from robot_lab_adapter.legged_training import BIPED_AIR_TIME_S, LeggedTrainingEnv
    env = LeggedTrainingEnv('berkeley_humanoid_lite_sim', 'humanoid_walk', num_envs=3, seed=0, threads=1, episode_s=2.0)
    assert env.num_feet == 2 and env.stand_height > 0.4
    names = env.contract.training_joint_names()
    deviating = {n for n, d in zip(names, env.deviation_joints) if d}
    assert 'leg_left_hip_roll_joint' in deviating and 'arm_right_elbow_pitch_joint' in deviating
    assert 'leg_left_knee_pitch_joint' not in deviating and 'leg_right_hip_pitch_joint' not in deviating
    env.reset_all()
    env.commands[:] = [[0.5, 0, 0], [0.5, 0, 0], [0, 0, 0]]
    env.feet_air[:] = [[0.3, 0.], [0., 0.], [0.3, 0.]]
    env.feet_contact[:] = [[0., 0.2], [0.1, 0.1], [0., 0.2]]
    # Foot 0 in the air, foot 1 down: single stance -> min(air 0.3 + dt, contact 0.2 + dt); both down: 0;
    # the third copy has no command.
    touch = np.array([[0., 10.], [10., 10.], [0., 10.]])
    _, terms, _ = env._rewards(touch, np.array([[[0., 0., 0.], [.3, .4, 0.]], [[0.] * 3] * 2, [[0.] * 3] * 2]))
    expected = min(0.2 + env.dt, BIPED_AIR_TIME_S) * 2.0 * env.dt / 3
    assert terms['feet_air_time_biped'] == pytest.approx(expected)
    assert terms['feet_slide'] == pytest.approx(-0.1 * 0.5 * env.dt / 3)
    obs, reward, done, info = env.step(np.zeros((3, env.act_dim)))
    assert np.all(np.isfinite(obs)) and np.all(np.isfinite(reward))


def test_anymal_template_is_the_legged_gym_contract(tmp_path):
    """robot_assets ANYmal trains in the legged_gym ANYmal C template (R3.6/R12, 2026-11-18)."""
    from robot_lab_adapter.legged_policy import PolicyContract
    from robot_lab_adapter.legged_templates import ANYMAL_POSE, write_template
    contract = PolicyContract.load(write_template('asset_anymal', tmp_path / 'lab_anymal'))
    assert contract.source['profile'] == 'asset_anymal' and contract.num_dofs == 12
    assert abs(contract.policy_period - 0.02) < 1e-9
    assert dict(zip(contract.training_joint_names(), contract.default_dof_pos.tolist())) == ANYMAL_POSE
    assert set(contract.rl_kp.tolist()) == {80.0} and set(contract.rl_kd.tolist()) == {2.0}


def test_height_scan_is_legged_gyms_grid_in_the_base_yaw_frame():
    from robot_lab_adapter.legged_policy import height_scan_points, height_scan_term, height_scan_world
    local = height_scan_points()
    assert local.shape == (187, 2)
    assert np.allclose(local[0], [-0.8, -0.5]) and np.allclose(local[1], [-0.8, -0.4])   # x-major
    world = height_scan_world([1.0, 2.0], np.pi / 2)
    assert np.allclose(world[0], [1.0 + 0.5, 2.0 - 0.8])                               # rotated by yaw
    assert np.allclose(height_scan_term([0.3, 0.5, 2.0]), [-1.0, 0.0, 5.0])


def test_height_scan_policy_config_round_trips_and_needs_the_heights():
    contract = PolicyContract.load(POLICY_ROOT / 'go2_himloco')
    section = policy_config(contract, 'go2', 'lab_walk_scan', height_scan=True)
    (key, values), = section.items()
    assert values['num_observations'] == 45 + 187 and values['observations'][-1] == 'height_scan'
    base = {'go2': dict(joint_names=contract.robot_joint_names, dt=contract.dt, decimation=contract.decimation,
                        num_of_dofs=contract.num_dofs)}
    parsed = PolicyContract.from_rl_sar(base, section, 'go2', 'lab_walk_scan')
    assert parsed.height_scan['x'] == [-0.8, 0.8, 17]
    policy = LeggedPolicy(parsed, session=_FakeSession(45 + 187))
    names = parsed.training_joint_names()
    state = LeggedState({n: 0.0 for n in names}, {n: 0.0 for n in names}, (1, 0, 0, 0), (0, 0, 0))
    with pytest.raises(ValueError, match='height_scan'):
        policy.observation(state, (0, 0, 0))
    state.height_scan = [0.32] * 187
    frame = policy.observation(state, (0, 0, 0))
    assert frame.shape == (232,) and np.allclose(frame[-187:], (0.32 - 0.5) * 5)


class _FakeSession:
    def __init__(self, width):
        self.width = width

    def get_inputs(self):
        from types import SimpleNamespace
        return [SimpleNamespace(name='obs', shape=[1, self.width])]


@pytest.mark.parametrize('device', DEVICES)
def test_a_blind_checkpoint_widens_with_zero_weights_on_the_new_inputs(tmp_path, device):
    blind = PPO(10, 3, 2, 4, hidden=(8, 8), device=device)
    with torch.no_grad():
        blind.model.norm.update(torch.randn(50, 10, device=device) * 2 + 1)
    blind.save(tmp_path / 'blind.pt')
    wide = PPO(14, 3, 2, 4, hidden=(8, 8), device=device)
    wide.load(tmp_path / 'blind.pt', widen=True)
    obs = torch.randn(5, 10, device=device)
    extra = torch.randn(5, 4, device=device) * 3
    with torch.no_grad():
        same = blind.model.distribution(obs).mean
        widened = wide.model.distribution(torch.cat([obs, extra], dim=1)).mean
    assert torch.allclose(same, widened, atol=1e-6)
    with pytest.raises(RuntimeError):
        PPO(14, 3, 2, 4, hidden=(8, 8)).load(tmp_path / 'blind.pt')       # widening is explicit


def test_a_checkpoint_widens_to_a_history_and_a_critic_that_sees_the_speed(tmp_path):
    old = PPO(5, 2, 2, 4, hidden=(8, 8))
    with torch.no_grad():
        old.model.norm.update(torch.randn(50, 5) * 2 + 1)
    old.save(tmp_path / 'old.pt')
    new = PPO(15, 2, 2, 4, hidden=(8, 8), critic_extra=3)
    new.load(tmp_path / 'old.pt', widen=True, history=3)
    obs, earlier, speed = torch.randn(4, 5), torch.randn(4, 10) * 3, torch.randn(4, 3)
    wide = torch.cat([obs, earlier], dim=1)
    with torch.no_grad():
        assert torch.allclose(old.model.distribution(obs).mean, new.model.distribution(wide).mean, atol=1e-6)
        assert torch.allclose(old.model.value(obs), new.model.value(wide, speed), atol=1e-6)
    assert torch.equal(new.model.norm.mean, old.model.norm.mean.repeat(3))
    new.save(tmp_path / 'new.pt')
    again = PPO(15, 2, 2, 4, hidden=(8, 8), critic_extra=3)
    again.load(tmp_path / 'new.pt', widen=True, history=3)      # nothing to widen any more
    for a, b in zip(new.model.state_dict().values(), again.model.state_dict().values()):
        assert torch.equal(a, b)


def test_the_critic_learns_from_the_speed_and_the_policy_does_not_see_it():
    """The return depends on nothing but the extra input here."""
    def value_loss(critic_extra):
        torch.manual_seed(0)
        agent = PPO(4, 2, 32, 5, hidden=(16, 16), gamma=0., entropy=0., critic_extra=critic_extra,
                    mirror=(np.array([1, 0, 3, 2]), np.ones(4), np.array([1, 0]), np.ones(2)),
                    mirror_samples=True, mirror_extra=(1., -1., 1.))
        rng = np.random.default_rng(0)
        draw = lambda width: rng.normal(size=(32, width)).astype(np.float32)  # noqa: E731
        for _ in range(60):
            for _ in range(5):
                obs, speed = draw(4), draw(3)
                agent.act(obs, speed if critic_extra else None)
                agent.record(3 * speed[:, 0], np.zeros(32, bool), np.zeros(32, bool))
            stats = agent.update(draw(4), draw(3) if critic_extra else None)
        return stats['value_loss']
    assert value_loss(3) < .2 * value_loss(0)
    with pytest.raises(ValueError, match='extra inputs'):
        PPO(4, 2, 2, 4, critic_extra=3, mirror_samples=True,
            mirror=(np.arange(4), np.ones(4), np.arange(2), np.ones(2)))


def test_a_history_starts_with_the_first_observation_and_runs_newest_first():
    from robot_lab_adapter.legged_symmetry import mirror_map
    env = _env('unitree_go2', 'walk', history=3)
    size = env.frame_dim
    first = env.reset_all()
    assert first.shape == (2, env.obs_dim) and env.obs_dim == 3 * size
    for k in range(1, 3):
        np.testing.assert_array_equal(first[:, k * size:(k + 1) * size], first[:, :size])
    second = env.step(np.full((2, env.act_dim), .3))[0]
    np.testing.assert_array_equal(second[:, size:], first[:, :2 * size])
    env._reset(np.array([1]))                         # robot 1 starts again, robot 0 goes on
    third = env.observations()
    np.testing.assert_array_equal(third[0, size:], second[0, :2 * size])
    np.testing.assert_array_equal(third[1].reshape(3, size), np.repeat(third[1:, :size], 3, axis=0))
    single = mirror_map(_env('unitree_go2', 'walk'))
    index, sign, _, _ = mirror_map(env)
    for k in range(3):
        np.testing.assert_array_equal(index[k * size:(k + 1) * size], single[0] + k * size)
        np.testing.assert_array_equal(sign[k * size:(k + 1) * size], single[1])
    with pytest.raises(ValueError, match='history'):
        _env('unitree_go2', 'walk', terrain='rough', height_scan=True, history=2)


def test_the_true_speed_is_the_base_frames():
    env = _env('unitree_go2', 'walk')
    env.reset_all()
    qpos, qvel = env._split(env.state)
    qpos[:, 3:7] = [np.sqrt(.5), 0, 0, np.sqrt(.5)]    # a quarter turn to the left
    qvel[:, 0:3] = [0., .5, .1]
    np.testing.assert_allclose(env.true_speed(), [[.5, 0., .1]] * 2, atol=1e-6)


def test_a_policy_with_a_history_runs_as_it_was_trained(tmp_path):
    """The deployed policy sees exactly the trainer's observations, and its speed input stays behind."""
    pytest.importorskip('onnxruntime')
    from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract
    env = _env('asset_val_description_valkyrie_sim', 'walk', history=4)
    model, policy_dir = _export(tmp_path, 'asset_val_description_valkyrie_sim', env.obs_dim, env.act_dim, critic_extra=3,
                                history=4, critic_velocity=True, gait_hz=env.task.gait_hz)
    contract = PolicyContract.load(policy_dir)
    assert contract.source['input_width'] == env.obs_dim and contract.num_observations == env.frame_dim
    policy = LeggedPolicy(contract, model_path=str(policy_dir / 'policy.onnx'))
    policy.reset()
    obs = env.reset_all()
    env.clock[:] = 0.
    command = (.4, .1, -.2)
    env.commands[:] = command
    env.first_frame[:] = True
    obs = env.observations()
    for _ in range(6):
        qpos, qvel = env._split(env.state)
        state = LeggedState(dict(zip(env.names, qpos[0, env.qpos_index])),
                            dict(zip(env.names, qvel[0, env.qvel_index])), qpos[0, 3:7], qvel[0, 3:6])
        policy.step(state, command)
        with torch.no_grad():
            expected = model.distribution(torch.as_tensor(obs)).mean[0].numpy()
        np.testing.assert_allclose(policy.actions, np.clip(expected, contract.clip_actions_lower, contract.clip_actions_upper), atol=2e-4)
        obs = env.step(np.repeat(policy.actions[None, :], 2, axis=0))[0]


def test_stairs_env_observes_the_step_ahead(go2_env):
    from robot_lab_adapter.legged_training import LeggedTrainingEnv
    env = LeggedTrainingEnv('unitree_go2', 'walk', num_envs=1, seed=0, threads=1, episode_s=2.0,
                            terrain='stairs', height_scan=True)
    env.set_terrain_level(1.0)
    assert env.obs_dim == 45 + 187
    qpos, _ = env._split(env.state)
    qpos = qpos.copy()
    qpos[0, :3] = [0.85, 0.0, 0.32]          # just before the first riser (1.0 m), facing +x
    qpos[0, 3:7] = [1, 0, 0, 0]
    heights = env.scan_heights(qpos)[0].reshape(17, 11)
    assert np.allclose(heights[:8], 0.32)     # behind and at the base: the flat pad
    assert np.all(heights[-3:] < 0.32 - 0.1)  # 0.6-0.8 m ahead: up the first step
    assert env.observations().shape == (1, 232)


def test_the_deployed_height_scan_sees_the_floor_under_the_robot(go2_env):
    # Points under the trunk read -1e3 m when a ray kept meeting the robot
    # (2026-11-19); the policy then stood still on flat ground.
    import mujoco
    from robot_lab_adapter.legged_policy import height_scan_world
    from robot_lab_mujoco.mujoco_spawner import height_scan
    env = go2_env
    model, data = env.model, mujoco.MjData(env.model)
    qpos, _ = env._split(env.state)
    data.qpos[:] = qpos[0][:model.nq]
    mujoco.mj_forward(model, data)
    free = next(j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
    root = int(model.body_rootid[model.jnt_bodyid[free]])
    base = data.xpos[model.jnt_bodyid[free]]
    ground = height_scan(model, data, height_scan_world(base[:2], 0.), base[2] + 1.0, root)
    np.testing.assert_allclose(ground, 0.0, atol=.01)


NATIVE = """
<mujoco>
  <compiler angle="radian" meshdir="assets"/>
  <option iterations="1"/>
  <default><default class="visual"><geom contype="0" conaffinity="0"/></default><default class="foot"/></default>
  <asset><mesh name="shell" file="shell.stl"/></asset>
  <worldbody>
    <light pos="0 0 1"/>
    <body name="torso"><freejoint/><light pos="0 0 1"/>
      <geom class="shell" type="box" size=".1 .1 .1"/>
      <body name="leg"><joint name="hip"/><geom class="foot" size=".02"/></body>
    </body>
  </worldbody>
  <actuator><position name="hip" joint="hip" kp="3"/></actuator>
  <keyframe><key qpos="0 0 0 1 0 0 0 0"/></keyframe>
</mujoco>"""


def test_a_native_plant_keeps_the_robot_and_replaces_its_actuators(tmp_path):
    import types
    import xml.etree.ElementTree as ET
    from robot_lab_adapter.legged_native import SENSORS, native_plant
    path = tmp_path / 'robot.xml'
    path.write_text(NATIVE)
    contract = types.SimpleNamespace(
        dt=.004, decimation=5, num_dofs=1, wheel_indices=[], rl_kp=[20.], rl_kd=[.5], torque_limits=[5.],
        default_dof_pos=[.1], training_joint_names=lambda: ['hip'])
    root = ET.fromstring(native_plant(path, contract, '^foot$'))
    actuators = list(root.find('actuator'))
    assert [a.get('name') for a in actuators] == ['hip_pd']
    assert not list(root.iter('light')) and root.find('keyframe') is None
    assert root.find('option').get('iterations') is None and root.find('option').get('timestep') == '0.004'
    assert root.find('asset/mesh').get('file') == str((tmp_path / 'assets/shell.stl').resolve())
    shell, foot = (next(g for g in root.iter('geom') if g.get('class') == name) for name in ('shell', 'foot'))
    assert (shell.get('contype'), shell.get('conaffinity'), foot.get('contype')) == ('0', '0', None)
    assert {s.get('name') for s in root.find('sensor')} == {SENSORS['linvel'], SENSORS['gyro']}
    with pytest.raises(ValueError, match='No geom class'):
        native_plant(path, contract, '^sole$')


def test_initial_action_noise_reaches_the_actor():
    agent = PPO(6, 2, 4, 4, hidden=(8,), init_std=.4)
    np.testing.assert_allclose(agent.model.log_std.exp().detach().numpy(), .4, rtol=1e-5)


def test_single_axis_commands_and_a_narrow_tolerance(go2_env):
    import dataclasses
    from robot_lab_adapter.legged_training import LeggedTrainingEnv
    env = LeggedTrainingEnv('unitree_go2', 'walk', num_envs=1, seed=0, threads=1, episode_s=2.0)
    task = env.task
    counts = {}
    for share in (0., 1.):
        env.task = dataclasses.replace(task, single_axis=share)
        counts[share] = set()
        for _ in range(60):
            env._sample_commands(np.arange(1))
            counts[share].add(int(np.count_nonzero(env.commands)))
    assert 3 in counts[0.] and max(counts[1.]) == 1
    env.task = dataclasses.replace(task, slow_share=1.)
    for _ in range(60):
        env._sample_commands(np.arange(1))
        assert abs(env.commands[0, 0]) <= .5 * max(np.abs(task.lin_vel_x))
    env.commands[:] = [.25, 0., 0.]
    touch, weight, earned = np.zeros((1, env.num_feet)), task.rewards['tracking_lin_vel'] * env.dt, {}
    for variance in (.25, .04):
        env.task = dataclasses.replace(task, tracking_variance=variance)
        earned[variance] = env._rewards(touch)[1]['tracking_lin_vel'] / weight
    assert earned[.25] < 1. and earned[.04] == pytest.approx(earned[.25] ** 6.25)


def test_the_gait_clock_is_observed_paid_and_exported(monkeypatch):
    _env('unitree_go2')                               # skips without the installed packages
    import dataclasses
    from robot_lab_adapter import legged_training as training
    from robot_lab_adapter.legged_policy import PolicyContract
    task = training.TASKS['humanoid_walk']
    task = dataclasses.replace(task, gait_hz=1.5, rewards=dict(task.rewards, gait_contact=1.0))
    monkeypatch.setitem(training.TASKS, 'humanoid_walk', task)
    env = training.LeggedTrainingEnv('berkeley_humanoid_lite_sim', 'humanoid_walk', num_envs=3, seed=0, threads=1, episode_s=2.0)
    obs = env.reset_all()
    assert obs.shape[1] == env.obs_dim == 3 + 3 + 3 + 3 * env.contract.num_dofs + 4
    env.commands[:] = [[.5, 0, 0], [.5, 0, 0], [0, 0, 0]]
    env.clock[:] = [0., np.pi, 0.]
    np.testing.assert_allclose(env.observations()[:, -4:], [[1, -1, 0, 0], [-1, 1, 0, 0], [-1, -1, 0, 0]], atol=1e-12)
    # Foot 0 up, foot 1 down: right for the first copy, both wrong for the second, one of two for the standing one.
    _, terms, _ = env._rewards(np.array([[0., 10.]] * 3), np.zeros((3, 2, 3)))
    assert terms['gait_contact'] == pytest.approx((2 + 0 + 1) * env.dt / 3)
    env.step(np.zeros((3, env.act_dim)))
    assert env.clock[0] == pytest.approx(2 * np.pi * 1.5 * env.dt)
    base = {'bhl': dict(joint_names=env.contract.robot_joint_names)}
    config = training.policy_config(env.contract, 'bhl', 'walk', gait_hz=1.5)
    contract = PolicyContract.from_rl_sar(base, config, 'bhl', 'walk')
    assert contract.gait_hz == 1.5 and contract.observations[-1] == 'phase'
    assert contract.num_observations == env.obs_dim


def test_op3_moves_only_its_legs(tmp_path):
    from robot_lab_adapter.legged_policy import PolicyContract
    from robot_lab_adapter.legged_templates import write_template
    contract = PolicyContract.load(write_template('menagerie_robotis_op3', tmp_path / 'lab_op3'))
    moving = {name for name, scale in zip(contract.training_joint_names(), contract.action_scale) if scale}
    assert len(moving) == 12 and not any('sho' in name or 'el' in name or 'head' in name for name in moving)


@pytest.mark.parametrize('rpy', ['0 0 0', '0.3 -0.5 1.1', '0.4 1.5707963267948966 0.2', '0.4 -1.5707963267948966 0.2'])
def test_locked_joints_keep_their_angle_and_only_the_named_links_collide(rpy):
    import mujoco
    from robot_lab_adapter.legged_native import locked_urdf
    link = ('<link name="%s"><inertial><origin xyz="0.1 0.02 0.03"/><mass value="1"/>'
            '<inertia ixx="0.01" iyy="0.02" izz="0.025" ixy="0" ixz="0" iyz="0"/></inertial>'
            '<collision><origin xyz="0.1 0.02 0.03"/><geometry><sphere radius="0.02"/></geometry></collision></link>')
    joint = ('<joint name="%s" type="revolute"><parent link="%s"/><child link="%s"/><origin xyz="0 0.1 0.2" rpy="%s"/>'
             '<axis xyz="%s"/><limit lower="-2" upper="2" effort="5" velocity="5"/></joint>')
    urdf = ('<robot name="r"><mujoco><compiler fusestatic="false"/></mujoco>' + ''.join(link % n for n in 'abc')
            + joint % ('lock', 'a', 'b', rpy, '0 1 1') + joint % ('move', 'b', 'c', '0 0 0', '1 0 0') + '</robot>')
    free = mujoco.MjModel.from_xml_string(urdf)
    held = mujoco.MjModel.from_xml_string(locked_urdf(urdf, ['move'], {'lock': 0.7}, '^c$'))
    assert (free.nq, held.nq, free.ngeom, held.ngeom) == (2, 1, 3, 1)
    first, second = mujoco.MjData(free), mujoco.MjData(held)
    first.qpos[:], second.qpos[:] = (0.7, -0.4), -0.4
    mujoco.mj_forward(free, first)
    mujoco.mj_forward(held, second)
    np.testing.assert_allclose(first.body('c').xpos, second.body('c').xpos, atol=1e-6)
    np.testing.assert_allclose(first.body('c').xmat, second.body('c').xmat, atol=1e-6)
    for wrong in (dict(moving=['missing']), dict(moving=['move'], angles={'move': 0.1}),
                  dict(moving=['move'], colliding='^d$')):
        with pytest.raises(ValueError):
            locked_urdf(urdf, **wrong)


def test_valkyrie_trains_its_legs_with_the_whole_upper_body_mass():
    env = _env('asset_val_description_valkyrie_sim', 'walk')
    model = env.model
    assert env.act_dim == model.nu == 12 and env.num_feet == 2 and model.nv == 18
    assert model.body_mass.sum() == pytest.approx(135.9, abs=0.1)
    colliding = [model.body(model.geom_bodyid[g]).name for g in range(model.ngeom)
                 if model.geom_bodyid[g] and (model.geom_contype[g] or model.geom_conaffinity[g])]
    assert sorted(colliding) == ['leftFoot', 'rightFoot']
    limits = dict(zip((model.actuator(i).name[:-3] for i in range(12)), model.actuator_forcerange[:, 1]))
    assert limits['leftHipYaw'] == 190 and limits['rightHipRoll'] == 350 and limits['rightAnkleRoll'] == 205
    assert dict(zip(env.contract.training_joint_names(), env.contract.rl_kp))['leftKneePitch'] == 600
    assert env.task.gait_hz == 1.1


def test_slope_episodes_start_square_to_the_hill_and_stand():
    import mujoco
    env = _env('unitree_b2', terrain='slopes', slope_deg=20.0)
    states = env._reset_state(40)
    qpos, _ = env._split(states)
    away = np.hypot(qpos[:, 0], qpos[:, 1]) > 0.5
    assert 20 <= away.sum() < 40, 'most start on the hills, some on the flat pad'
    tilts = []
    for q in qpos[away]:
        up = np.zeros(9)
        mujoco.mju_quat2Mat(up, q[3:7])
        up = up.reshape(3, 3)[:, 2]
        foot = q[None, :2] - up[None, :2] * (env.spawn_height + 0.02)
        assert np.dot(up, env.terrain_normal(foot)[0]) > 0.999
        assert q[2] - up[2] * (env.spawn_height + 0.02) == pytest.approx(env.terrain_height(foot)[0], abs=0.03)
        tilts.append(np.degrees(np.arccos(min(1.0, up[2]))))
    assert max(tilts) > 8.0
    for _ in range(int(round(1.0 / env.dt))):
        _, _, _, info = env.step(np.zeros((2, 12)))
        assert not np.any(info['fallen'])
    assert env.set_terrain_level(0.5) == pytest.approx(10.3, abs=0.1)
    assert env.model.hfield_data.min() >= 0.0 and env.model.hfield_data.max() <= 1.0


def test_feet_pressed_into_the_training_hills_are_pushed_up():
    """MuJoCo's native routine pushes them out sideways, and the robot learns to walk in a bog."""
    import mujoco
    env = _env('unitree_b2', terrain='slopes', slope_deg=20.0)
    native = int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)
    assert env.model.opt.disableflags & native
    assert not _env('unitree_b2').model.opt.disableflags & native
    qpos, _ = env._split(env._reset_state(40))
    data, sideways = mujoco.MjData(env.model), []
    for q in qpos[np.hypot(qpos[:, 0], qpos[:, 1]) > 0.5]:
        up = np.zeros(9)
        mujoco.mju_quat2Mat(up, q[3:7])
        up = up.reshape(3, 3)[:, 2]
        data.qpos[:] = q
        data.qpos[:3] -= 0.06 * up
        mujoco.mj_forward(env.model, data)
        sideways += [abs(contact.frame[:3] @ up) < 0.7 for contact in data.contact]
    assert len(sideways) > 60 and np.mean(sideways) < 0.4


def test_the_b2_walks_on_its_publishers_weights():
    from robot_lab_adapter.legged_training import TASKS, WALK_REWARDS
    rewards = dict(TASKS['walk'].rewards, **WALK_REWARDS['unitree_b2'])
    assert rewards['torques'] == -1e-5 and rewards['termination'] == TASKS['walk'].rewards['termination']


@pytest.mark.parametrize('robot, weight', [('unitree_b2', -40.0), ('unitree_go2', -40.0), ('unitree_a1', -40.0),
                                           ('asset_anymal', -40.0)])
def test_a_crouching_robot_loses_reward(robot, weight):
    env = _env(robot, 'walk')
    paid = []
    for drop in (0.0, 0.15):
        env.reset_all()
        env.commands[:] = 0.0
        qpos, _ = env._split(env.state)
        qpos[:, 2] = env.stand_height - drop + env.terrain_height(qpos[:, :2])
        paid.append(env._rewards(np.ones((env.num_envs, env.num_feet)))[1]['base_height'])
    assert paid[0] == pytest.approx(0.0, abs=1e-6)
    assert paid[1] == pytest.approx(weight * 0.15 ** 2 * env.dt, rel=1e-3)


@pytest.mark.parametrize('robot', sorted(TRAINABLE))
def test_the_mirror_pairs_left_and_right_joints(robot):
    from robot_lab_adapter.legged_symmetry import mirror_map
    env = _env(robot, 'walk')
    obs_index, obs_sign, partner, sign = mirror_map(env)
    assert len(obs_index) == env.obs_dim and len(partner) == env.act_dim
    x = np.random.default_rng(0).normal(size=env.obs_dim)
    np.testing.assert_allclose(obs_sign * (obs_sign * x[obs_index])[obs_index], x)
    np.testing.assert_array_equal(sign * sign[partner], np.ones(env.act_dim))
    # Only the joints of the midline (a waist, a neck) are their own partners.
    own = [env.names[i] for i in np.flatnonzero(partner == np.arange(env.act_dim))]
    assert all('waist' in name or 'head' in name for name in own)


def test_a_lopsided_robot_has_no_mirror(monkeypatch):
    from robot_lab_adapter.legged_symmetry import mirror_map
    env = _env('unitree_go2', 'walk')
    pose = env.contract.default_dof_pos.copy()
    pose[env.names.index('FL_calf_joint')] += .1
    monkeypatch.setattr(env.contract, 'default_dof_pos', pose)
    with pytest.raises(ValueError, match='default pose'):
        mirror_map(env)


def test_a_mirrored_go2_moves_as_the_mirror_image():
    from robot_lab_adapter.legged_symmetry import mirror_map
    env = _env('unitree_go2', 'walk')
    obs_index, obs_sign, partner, sign = mirror_map(env)
    env.reset_all()
    rng = np.random.default_rng(1)
    qpos, qvel = env._split(env.state)
    joints = env.contract.default_dof_pos + rng.uniform(-.2, .2, env.act_dim)
    speeds = rng.uniform(-1, 1, env.act_dim)
    base = np.array([0., 0., env.stand_height + .05, np.cos(.1), .6 * np.sin(.1), .8 * np.sin(.1), 0.])
    qpos[:, :7] = base, base * [1, -1, 1, 1, -1, 1, -1]
    velocity = np.array([.3, .2, 0., .4, -.3, .5])
    qvel[:, :6] = velocity, velocity * [1, -1, 1, -1, 1, -1]
    qpos[:, env.qpos_index] = joints, sign * joints[partner]
    qvel[:, env.qvel_index] = speeds, sign * speeds[partner]
    env.actions[:] = 0.
    for _ in range(15):
        env.commands[:] = [.4, .2, .3], [.4, -.2, -.3]
        obs = env.observations()
        # The model's own small asymmetries (link inertias) grow with time.
        np.testing.assert_allclose(obs[1], obs_sign * obs[0][obs_index], atol=.05)
        action = rng.uniform(-.5, .5, env.act_dim)
        env.step(np.stack([action, sign * action[partner]]))


def test_the_height_scan_and_the_gait_clock_are_mirrored(monkeypatch):
    import dataclasses
    from robot_lab_adapter import legged_training as training
    from robot_lab_adapter.legged_policy import height_scan_points
    from robot_lab_adapter.legged_symmetry import mirror_map
    env = _env('unitree_go2', 'walk', terrain='rough', height_scan=True)
    index, sign, _, _ = mirror_map(env)
    points = height_scan_points()
    np.testing.assert_allclose(points[index[-len(points):] - (env.obs_dim - len(points))], points * [1, -1])
    monkeypatch.setitem(training.TASKS, 'humanoid_walk',
                        dataclasses.replace(training.TASKS['humanoid_walk'], gait_hz=1.5))
    env = _env('berkeley_humanoid_lite_sim', 'humanoid_walk')
    env.reset_all()
    env.commands[:] = .5, 0, 0
    env.clock[:] = .7, .7 + np.pi                     # the other foot leads
    index, sign, _, _ = mirror_map(env)
    phase = env.observations()[:, -4:]
    np.testing.assert_allclose((sign * env.observations()[0][index])[-4:], phase[1], atol=1e-6)


def _mirror_rollout(agent, steps=5, envs=8):
    rng = np.random.default_rng(0)
    for step in range(steps):
        obs = rng.normal(size=(envs, 4)).astype(np.float32)
        actions = agent.act(obs)
        agent.record(-np.sum((actions - obs[:, :2]) ** 2, axis=1), np.zeros(envs, bool), np.zeros(envs, bool))
    return agent.update(rng.normal(size=(envs, 4)).astype(np.float32))


def test_mirrored_training_is_off_by_default_and_brings_the_two_sides_together():
    mirror = (np.array([1, 0, 3, 2]), np.array([1., 1., -1., -1.]), np.array([1, 0]), np.ones(2))
    options = dict(num_envs=8, steps=5, hidden=(16, 16), epochs=2, minibatches=2)

    def trained(updates=1, **extra):
        torch.manual_seed(0)
        agent = PPO(4, 2, **options, **extra)
        return agent, [_mirror_rollout(agent) for _ in range(updates)]

    plain, plain_stats = trained()
    watched, watched_stats = trained(mirror=mirror)
    assert 'mirror_error' not in plain_stats[0] and watched_stats[0]['mirror_error'] > 0
    for a, b in zip(plain.model.parameters(), watched.model.parameters()):
        assert torch.equal(a, b), 'measuring the asymmetry must not change the training'
    for extra in (dict(mirror_samples=True), dict(mirror_loss=5.0)):
        agent, stats = trained(updates=30, mirror=mirror, **extra)
        assert all(np.isfinite(v) for s in stats for v in s.values())
        assert stats[-1]['mirror_error'] < .5 * trained(updates=30, mirror=mirror)[1][-1]['mirror_error']
    with pytest.raises(ValueError, match='mirror map'):
        PPO(4, 2, **options, mirror_loss=1.0)


def test_a_lopsided_policy_leaves_out_the_mirrored_samples_it_cannot_learn_from():
    mirror = (np.array([1, 0, 3, 2]), np.array([1., 1., -1., -1.]), np.array([1, 0]), np.ones(2))
    options = dict(num_envs=8, steps=5, hidden=(16, 16), epochs=2, minibatches=2)

    def trained(offset, updates=1, **extra):
        torch.manual_seed(0)
        agent = PPO(4, 2, **options, init_std=.3, **extra)
        with torch.no_grad():
            agent.model.actor[-1].bias += torch.tensor([offset, 0.])
        return agent, [_mirror_rollout(agent) for _ in range(updates)]

    assert trained(0., mirror=mirror, mirror_samples=True)[1][0]['mirror_used'] > .5
    # Nothing usable: the update is that of the plain training, not one with half the gradient.
    lopsided, stats = trained(5., mirror=mirror, mirror_samples=True)
    assert stats[0]['mirror_used'] == 0
    for a, b in zip(lopsided.model.parameters(), trained(5.)[0].model.parameters()):
        assert torch.equal(a, b)
    # The mirror loss still brings such a policy's two sides together.
    pulled = trained(5., updates=30, mirror=mirror, mirror_loss=5.0)[1]
    assert pulled[-1]['mirror_error'] < .9 * trained(5., updates=30, mirror=mirror)[1][-1]['mirror_error']


def test_a_share_of_the_robots_explores_with_less_noise():
    mirror = (np.array([1, 0, 3, 2]), np.array([1., 1., -1., -1.]), np.array([1, 0]), np.ones(2))
    options = dict(num_envs=8, steps=5, hidden=(16, 16), epochs=2, minibatches=2)
    torch.manual_seed(0)
    agent = PPO(4, 2, **options, quiet_share=.25)
    quiet = agent.noise_scale[:, 0] < 1
    assert quiet.sum() == 2
    obs = np.zeros((8, 4), np.float32)
    draws = np.array([agent.act(obs) for agent.step in [0] * 2000])
    spread = draws.std((0, 2))
    assert spread[~quiet.numpy()] == pytest.approx(1., abs=.05) and spread[quiet.numpy()] == pytest.approx(.4, abs=.03)
    # The first minibatches see the rollout policy itself, also for the mirrored samples: no change yet.
    for extra in ({}, dict(mirror=mirror, mirror_samples=True)):
        torch.manual_seed(0)
        agent = PPO(4, 2, **options, quiet_share=.25, normalize=False, learning_rate=0., desired_kl=0., **extra)
        stats = _mirror_rollout(agent)
        assert all(np.isfinite(v) for v in stats.values()) and stats['kl'] == pytest.approx(0., abs=1e-3)
        torch.manual_seed(0)
        agent = PPO(4, 2, **options, quiet_share=.25, **extra)
        assert all(np.isfinite(v) for _ in range(30) for v in _mirror_rollout(agent).values())
    assert PPO(4, 2, **options).noise_scale is None
    with pytest.raises(ValueError, match='quiet_share'):
        PPO(4, 2, **options, quiet_share=1.5)


def test_trot_pairs_are_the_diagonal_feet():
    from robot_lab_adapter.legged_training import trot_pairs
    # Order of the feet in the model: front right, front left, rear right, rear left.
    assert trot_pairs([[.3, -.1, 0], [.3, .1, 0], [-.3, -.1, 0], [-.3, .1, 0]]) == ((1, 2), (0, 3))
    with pytest.raises(ValueError):
        trot_pairs(np.zeros((2, 3)))


def test_gait_rewards_pay_for_a_trot_and_not_for_standing_under_a_command():
    from robot_lab_adapter.legged_training import stepping_reward, trot_reward
    pairs = ((0, 3), (1, 2))
    # Standing for a while, and the middle of a trot: one diagonal in the air, the other down.
    air = np.array([[0., 0., 0., 0.], [.15, 0., 0., .15], [.15, .15, 0., 0.]])
    contact = np.array([[2., 2., 2., 2.], [0., .15, .15, 0.], [0., 0., .15, .15]])
    moving, resting = np.ones(3, dtype=bool), np.zeros(3, dtype=bool)
    assert stepping_reward(air, contact, moving) == pytest.approx([0., .6, .6])
    assert stepping_reward(air, contact, resting)[0] == pytest.approx(1.2)
    trot = trot_reward(air, contact, pairs, moving)
    assert trot[1] == pytest.approx(1.) and trot[0] < .05 and trot[2] < .5
    assert not trot_reward(air, contact, pairs, resting).any()


def test_soft_landing_charges_the_speed_a_foot_had_before_it_touches_down():
    env = _env('unitree_go2', 'walk')
    assert 'feet_impact' not in env.task.rewards
    env.set_rewards(dict(env.task.rewards, feet_impact=-1.))
    falling, still = np.zeros((2, 4, 3)), np.zeros((2, 4, 3))
    falling[0, :, 2] = [-2., -1., 3., 0.]
    down = np.array([[10., 0., 10., 10.], [10.] * 4])
    # In the air nothing is charged; then foot 0 lands at 2 m/s, foot 1 stays up, foot 2 was rising.
    assert env._rewards(np.zeros((2, 4)), falling)[1]['feet_impact'] == 0
    assert env._rewards(down, still)[1]['feet_impact'] == pytest.approx(-4. * env.dt / 2)
    assert env._rewards(down, still)[1]['feet_impact'] == 0
    env._rewards(np.zeros((2, 4)), falling)
    env._reset(np.array([0]))
    assert env._rewards(down, still)[1]['feet_impact'] == 0


def test_foot_velocity_is_measured_in_the_world_frame():
    """Along the tilted shin, a foot that swings down to the ground hardly moves (r6 of the B2 learned that)."""
    import mujoco
    env = _env('unitree_go2', 'walk')
    data = mujoco.MjData(env.model)
    data.qpos[:] = env._split(env.state)[0][0]
    data.qvel[:] = env.rng.normal(0., 2., env.model.nv)
    mujoco.mj_forward(env.model, data)
    step, now = 1e-6, data.site_xpos.copy()
    mujoco.mj_integratePos(env.model, data.qpos, data.qvel, step)
    mujoco.mj_kinematics(env.model, data)
    sites = [env.model.site('training_foot_%d' % index).id for index in range(env.num_feet)]
    assert data.sensordata[env.sensor_foot_velocity] == pytest.approx((data.site_xpos - now)[sites] / step, abs=1e-3)


def test_gait_rewards_are_off_unless_asked_for():
    from robot_lab_adapter.legged_training import _feet
    env = _env('unitree_go2', 'walk')
    assert not {'stepping', 'trot'} & set(env.task.rewards)
    bodies = [env.model.body(body).name for body, _, _, _ in _feet(env.model)]
    assert [{bodies[i][:2].upper() for i in pair} for pair in env.trot_pairs] == [{'FL', 'RR'}, {'FR', 'RL'}]
    env.set_rewards(dict(env.task.rewards, stepping=5., trot=10.))
    env.step(np.zeros((2, env.act_dim)))
    assert {'stepping', 'trot'} <= set(env.term_sums)
