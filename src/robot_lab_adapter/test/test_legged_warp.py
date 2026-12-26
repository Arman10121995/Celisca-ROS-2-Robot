"""MuJoCo Warp physics of the legged trainer against mujoco.rollout (needs the GPU environment)."""
import sys
from pathlib import Path

import numpy as np
import pytest

warp = pytest.importorskip('warp', reason='needs scripts/provision_mujoco_warp.sh and scripts/gpu_torch_env.sh')
pytest.importorskip('mujoco_warp')
if not warp.is_cuda_available():
    pytest.skip('needs a CUDA device', allow_module_level=True)

pkg = Path(__file__).resolve().parents[1]
if str(pkg) not in sys.path:
    sys.path.insert(0, str(pkg))

COUNT = 24


@pytest.fixture(scope='module')
def env():
    from ament_index_python.packages import get_package_share_directory
    try:
        get_package_share_directory('robot_lab_mujoco')
        get_package_share_directory('robot_lab_robots')
    except Exception:  # noqa: BLE001
        pytest.skip('installed robot_lab packages are needed for the MuJoCo model')
    from robot_lab_adapter.legged_training import LeggedTrainingEnv, Randomization
    return LeggedTrainingEnv('unitree_a1', 'walk', num_envs=COUNT, seed=0, threads=2, terrain='slopes',
                             randomization=Randomization(variants=3), latency_s=0.01, physics='warp')


def _both(env, scale):
    """Last states and foot contacts of one policy step on the CPU and on the GPU."""
    from mujoco import rollout
    c = env.contract
    control = np.zeros((COUNT, c.decimation, env.model.nu))
    control[:, :, env.actuator_index] = c.default_dof_pos + env.rng.normal(0, scale, (COUNT, c.decimation, c.num_dofs))
    states, sensors = rollout.rollout([env.models[v] for v in env.variant], env.threads, env.state, control)
    state, sensor = env.warp.step(env.state, control)
    return states[:, -1], state, sensors[:, -1][:, env.sensor_touch] > 1.0, sensor[:, env.sensor_touch] > 1.0


@pytest.mark.parametrize('level', (1.0, 0.3))
def test_a_policy_step_agrees_with_the_cpu(env, level):
    """Every variant, a different target in each substep, and the hills of the current level."""
    env.set_terrain_level(level)
    env.reset_all()
    for _ in range(15):
        env.step(env.rng.normal(0, 0.3, (COUNT, env.act_dim)))
    cpu, gpu, cpu_contact, gpu_contact = _both(env, 0.1)
    error = np.abs(cpu - gpu)
    assert cpu_contact.any()
    assert np.median(error[:, 1:1 + env.model.nq]) < 1e-4
    assert np.quantile(error[:, 1:1 + env.model.nq], 0.95) < 5e-3
    assert (cpu_contact == gpu_contact).mean() > 0.95


def test_each_robot_keeps_its_variant(env):
    env.reset_all()
    np.testing.assert_array_equal(env.variant, np.arange(COUNT) % 3)
    # In the air only the motor strength and the masses matter, and all variants agree.
    env.state[:, 3] += 2.0
    cpu, gpu, *_ = _both(env, 0.3)
    np.testing.assert_allclose(gpu[:, 1:1 + env.model.nq], cpu[:, 1:1 + env.model.nq], atol=1e-4)


def test_a_state_that_is_not_finite_ends_the_episode(env):
    env.reset_all()
    before = env.warp.diverged
    env.state[5, 1 + env.model.nq] = np.nan
    _, _, done, info = env.step(np.zeros((COUNT, env.act_dim)))
    assert env.warp.diverged == before + 1
    assert done[5] and info['fallen'][5]
    assert np.isfinite(env.state).all() and np.isfinite(env.observations()).all()
