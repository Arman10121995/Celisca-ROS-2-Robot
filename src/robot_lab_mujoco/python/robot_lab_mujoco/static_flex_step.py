"""Opt-in reuse of world-only flex bounds in the private Robot Lab MuJoCo build.

The simulation owns the model. Flex geometry, connectivity and radii must
remain fixed while this stepper is in use. Collision masks can still change.
"""
import ctypes

import numpy as np


class StaticFlexStep:
    """Only request reuse on consecutive steps of the same model and data."""

    def __init__(self, mujoco, model, data):
        if not (model.nflex and np.all(model.flex_rigid)
                and not np.any(model.flex_interp) and not np.any(model.flex_vertbodyid)
                and model.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_MIDPHASE)):
            raise ValueError('Static flex reuse requires only rigid world flexes and disabled midphase')
        if mujoco.mj_versionString() != '3.12.0':
            raise ValueError('The private static flex build requires MuJoCo 3.12.0')
        # Resolve against the bindings that actually run mj_step. Never load a
        # second copy of the engine or pass data between different libraries.
        from mujoco import _functions
        try:
            self._once = ctypes.CDLL(_functions.__file__).mj_robotLabStaticFlexOnce
            self._addresses = model._address, data._address
        except (AttributeError, OSError) as exc:
            raise ValueError('Static flex extension is unavailable in the loaded engine') from exc
        self._once.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        self._once.restype = ctypes.c_int
        self._model, self._data = model, data
        self._standard_step = mujoco.mj_step
        self._expected_time = None
        self.reused = 0

    def step(self, model, data):
        if self._model is not model or self._data is not data:
            raise ValueError('Static flex state belongs to another simulation')
        consecutive = data.time > 0 and data.time == self._expected_time
        self._expected_time = None
        if consecutive:
            self._once(*self._addresses)
        try:
            self._standard_step(model, data)
        finally:
            if consecutive:
                self.reused += self._once(None, None)
        self._expected_time = data.time


def next_deadline(previous, started, finished, period, max_lag_ticks):
    """Advance one real physics tick, clipping accumulated lag after a stall."""
    return max((started if previous is None else previous) + period, finished - max_lag_ticks * period)
