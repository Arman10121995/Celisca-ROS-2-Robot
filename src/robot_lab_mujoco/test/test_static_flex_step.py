"""One-step reuse requests must be local to a matching initialized world."""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from robot_lab_mujoco.static_flex_step import StaticFlexStep


def _model():
    return SimpleNamespace(nflex=1, flex_rigid=[1], flex_interp=[0], flex_vertbodyid=[0, 0, 0],
                           opt=SimpleNamespace(disableflags=4), _address=11)


def _engine():
    return SimpleNamespace(mjtDisableBit=SimpleNamespace(mjDSBL_MIDPHASE=4),
                           mj_versionString=lambda: '3.12.0', mj_step=Mock())


@pytest.mark.parametrize('modified', [
    dict(nflex=0), dict(flex_rigid=[0]), dict(flex_interp=[1]), dict(flex_vertbodyid=[0, 2, 0]),
    dict(opt=SimpleNamespace(disableflags=0)),
])
def test_dynamic_geometry_and_active_midphase_are_rejected(modified):
    model = _model()
    vars(model).update(modified)
    with pytest.raises(ValueError, match='rigid world'):
        StaticFlexStep(_engine(), model, None)


def test_one_shot_clears_after_reset_and_exceptions(monkeypatch):
    pytest.importorskip('mujoco')
    library = Mock()
    request = library.mj_robotLabStaticFlexOnce
    request.return_value = 0
    monkeypatch.setattr('robot_lab_mujoco.static_flex_step.ctypes.CDLL', lambda _: library)
    model, data, engine = _model(), SimpleNamespace(time=0., _address=22), _engine()

    def advance(model, data):
        data.time += .002

    engine.mj_step.side_effect = advance
    reuse = StaticFlexStep(engine, model, data)
    reuse.step(model, data)
    request.assert_not_called()
    reuse.step(model, data)
    assert [call.args for call in request.call_args_list] == [(11, 22), (None, None)]
    data.time = 0.
    request.reset_mock()
    reuse.step(model, data)
    request.assert_not_called()
    engine.mj_step.side_effect = RuntimeError('interrupted')
    with pytest.raises(RuntimeError, match='interrupted'):
        reuse.step(model, data)
    request.assert_called_with(None, None)
    request.reset_mock()
    engine.mj_step.side_effect = advance
    reuse.step(model, data)
    request.assert_not_called()
    with pytest.raises(ValueError, match='another simulation'):
        reuse.step(_model(), data)


def test_deadline_includes_catch_up_work_and_limits_lag():
    from robot_lab_mujoco.static_flex_step import next_deadline
    period = .004
    first = next_deadline(None, 1., 1.009, period, 8)
    second = next_deadline(first, 1.009, 1.011, period, 8)
    third = next_deadline(second, 1.011, 1.0119, period, 8)
    assert (first, second, third) == pytest.approx((1.004, 1.008, 1.012))
    assert next_deadline(third, 1.012, 5., period, 8) == pytest.approx(4.968)
    assert next_deadline(third, 1.012, 5., period, 0) == 5.
    assert next_deadline(None, 5., 5.003, period, 8) == pytest.approx(5.004)
