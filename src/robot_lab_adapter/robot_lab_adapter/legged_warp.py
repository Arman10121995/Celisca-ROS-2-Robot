"""MuJoCo Warp physics for the legged trainer (``legged_train train --physics warp``).

``WarpRollout`` advances every robot by one policy step on the GPU, from the
same models, states and controls as ``mujoco.rollout``. It computes in single
precision, so contact-rich steps differ slightly from the CPU's. Needs
scripts/provision_mujoco_warp.sh and scripts/gpu_torch_env.sh on the Orin.
"""
import numpy as np

# Room for contacts (shared by all robots) and constraint rows (each robot's own).
CONTACTS_PER_ROBOT = 100
CONSTRAINTS_PER_ROBOT = 200
# Set by mj_setConst for the renderer, statistics or the CPU solver only.
UNUSED_BY_WARP = ('dof_M0', 'stat')


class WarpRollout:
    """``step(state, control)`` for *count* robots; robot i uses model ``i % len(models)``."""

    def __init__(self, models, count, decimation, contacts=CONTACTS_PER_ROBOT, constraints=CONSTRAINTS_PER_ROBOT):
        import mujoco_warp as mjw
        import warp as wp
        if not wp.is_cuda_available():
            raise RuntimeError('--physics warp needs a CUDA device')
        self.wp, model = wp, models[0]
        self.nq, self.nv, self.count, self.decimation = model.nq, model.nv, count, decimation
        if model.na:
            raise ValueError('actuators with a state are not supported by WarpRollout')
        varied = self._varied_fields(models)
        self.model = mjw.put_model(model, batch_sizes={name: len(models) for name in varied})
        for name, values in varied.items():
            target = getattr(self.model, name)
            target.assign(values.astype(np.float32).reshape(target.numpy().shape))
        self.model.opt.warn_overflow = 0        # counted in step() instead of printed per robot
        self.data = mjw.make_data(model, nworld=count, nconmax=contacts, njmax=constraints)
        kinds = mjw.OverflowType
        self._lost = int(kinds.NEFC | kinds.NJMAX_NNZ | kinds.BROADPHASE | kinds.NARROWPHASE | kinds.HFIELD)
        self.overflows = 0      # robot steps that lost contacts or constraints for lack of room
        self.diverged = 0       # robot steps that ended in a state that is not finite
        self._controls = [wp.zeros_like(self.data.ctrl) for _ in range(decimation)]
        mjw.step(self.model, self.data)         # compiles the kernels (minutes, the first time)
        wp.synchronize()
        with wp.ScopedCapture() as capture:
            for control in self._controls:
                wp.copy(self.data.ctrl, control)
                mjw.step(self.model, self.data)
        self._graph = capture.graph
        # With CUDA 12 drivers the first replay of a graph can be wrong (Warp GH-2096).
        wp.synchronize()
        wp.capture_launch(self._graph)
        wp.synchronize()
        self.data.overflow.zero_()

    @staticmethod
    def _varied_fields(models):
        """Model arrays that differ between the variants, stacked."""
        import mujoco_warp as mjw
        varied = {}
        for name in dir(models[0]):
            first = getattr(models[0], name)
            if name.startswith('_') or name in UNUSED_BY_WARP or not isinstance(first, np.ndarray):
                continue
            values = [getattr(model, name) for model in models]
            if all(np.array_equal(first, value) for value in values[1:]):
                continue
            if name not in mjw.Model.__dataclass_fields__:
                raise ValueError('MuJoCo Warp cannot vary %s between robots' % name)
            varied[name] = np.stack(values)
        return varied

    def set_heightfield(self, data):
        """The terrain of every robot (MjModel.hfield_data)."""
        self.model.hfield_data.assign(np.asarray(data, dtype=np.float32).ravel())

    def step(self, state, control):
        """Last state and sensor data after ``control`` (robots, substeps, actuators)."""
        wp, data, nq = self.wp, self.data, self.nq
        state = np.asarray(state)
        data.time.assign(state[:, 0].astype(np.float32))
        data.qpos.assign(state[:, 1:1 + nq].astype(np.float32))
        data.qvel.assign(state[:, 1 + nq:1 + nq + self.nv].astype(np.float32))
        data.qacc_warmstart.zero_()             # as mujoco.rollout
        for substep, target in enumerate(self._controls):
            target.assign(control[:, substep].astype(np.float32))
        wp.capture_launch(self._graph)
        result = np.concatenate([data.time.numpy()[:, None], data.qpos.numpy(), data.qvel.numpy()],
                                axis=1).astype(np.float64)
        sensors = data.sensordata.numpy().astype(np.float64)
        overflow = data.overflow.numpy()
        if overflow.any():
            self.overflows += int(np.count_nonzero(overflow & self._lost))
            data.overflow.zero_()
        bad = ~(np.isfinite(result).all(axis=1) & np.isfinite(sensors).all(axis=1))
        if bad.any():
            # Below the floor counts as a fall, so the episode ends and restarts.
            self.diverged += int(bad.sum())
            result[bad] = state[bad]
            result[bad, 3] = -10.0
            result[bad, 1 + nq:] = 0.0
            sensors[bad] = 0.0
        return result, sensors
