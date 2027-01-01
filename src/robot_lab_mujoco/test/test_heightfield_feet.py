"""A foot pressed hard onto a heightfield is mostly pushed up, not sideways."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from robot_lab_mujoco.mujoco_spawner import _feet_on_heightfields  # noqa: E402

SLOPE = math.radians(15.)
FOOT = .032     # m, the B2's
CELLS, HALF = 41, 2.
SCENE = f'''<mujoco><option timestep=".005" integrator="implicitfast"/>
<asset><hfield name="hill" nrow="{CELLS}" ncol="{CELLS}" size="{HALF} {HALF} {2 * HALF * math.tan(SLOPE)} 1"/></asset>
<worldbody>
<geom name="hill" type="hfield" hfield="hill" pos="0 0 {-HALF * math.tan(SLOPE)}"/>
<body name="foot"><freejoint/><geom name="foot" type="sphere" size="{FOOT}" mass="5"/></body>
</worldbody></mujoco>'''
NORMAL = np.array([-math.sin(SLOPE), 0., math.cos(SLOPE)])


def _model():
    model = mujoco.MjModel.from_xml_string(SCENE)
    model.hfield_data[:] = np.tile(np.linspace(0., 1., CELLS), CELLS)
    return model


def _sideways(model, depth):
    """Share of contacts pushing more than 45 degrees off the normal, feet pressed in by *depth*."""
    data, off = mujoco.MjData(model), []
    for x, y in np.random.default_rng(1).uniform(-1, 1, (200, 2)):
        data.qpos[:3] = np.array([x, y, x * math.tan(SLOPE)]) + NORMAL * (FOOT - depth)
        data.qpos[3:7] = 1, 0, 0, 0
        mujoco.mj_forward(model, data)
        assert data.ncon
        off += [abs(contact.frame[:3] @ NORMAL) < math.cos(math.radians(45.)) for contact in data.contact]
    return float(np.mean(off))


def test_a_foot_pressed_into_a_hill_is_pushed_up():
    model = _model()
    before = _sideways(model, 1.5 * FOOT)
    assert _feet_on_heightfields(model)
    after = _sideways(model, 1.5 * FOOT)
    assert before > .9
    assert after < .5 * before


def test_only_scenes_with_a_heightfield_change():
    model = mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom type="plane" size="1 1 .1"/></worldbody></mujoco>')
    flags = model.opt.disableflags
    assert not _feet_on_heightfields(model)
    assert model.opt.disableflags == flags
