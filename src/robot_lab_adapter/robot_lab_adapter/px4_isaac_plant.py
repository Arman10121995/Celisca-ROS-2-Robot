"""PX4 SITL flying the Iris plant on Isaac Sim physics (V5).

The MuJoCo plant's vehicle, rotor model, sensors, GPS and lockstep MAVLink
loop (``px4_mujoco_plant``), with Isaac Sim (PhysX) stepping the body: the
physics runs in Isaac's own Python (``robot_lab_isaac/px4_isaac_server.py``)
and this process exchanges one world-frame wrench for one state per 4 ms
step. The map is the same static geometry the Isaac spawner builds for
ground robots (its world-shape records, heightmaps as meshes).
"""
import argparse
import json
import os
import subprocess
import tempfile

import numpy as np

from robot_lab_adapter.px4_mujoco_plant import DT, INERTIA, MASS, REST_HEIGHT_M, Plant, quat_rotate, run

# The MuJoCo plant's frame and gear boxes: half extents and centre in the body frame.
BOXES = ((.18, .18, .04, 0., 0., 0.), (.12, .12, .11, 0., 0., -.13))


class _Logger:
    def info(self, message):
        print(message, flush=True)

    warn = warning = info


def world_shapes(world_path):
    """The Isaac spawner's static world records for an SDF world, without a ROS node."""
    if not world_path:
        return []
    from robot_lab_isaac.isaac_spawner import IsaacSpawner

    class Shim:
        get_logger = staticmethod(lambda: _Logger())
        _textured_visual_records = IsaacSpawner._textured_visual_records
        _stage_heightfield = IsaacSpawner._stage_heightfield

    return IsaacSpawner._world_shapes(Shim(), world_path) or []


class IsaacPlant(Plant):
    """Plant with Isaac Sim physics; the MuJoCo Plant's rotors, sensors and GPS."""

    def __init__(self, world_path, spawn, seed=0, log_path=None):
        from robot_lab_utils.isaac_env import find_isaac_python, isaac_preload_libraries
        isaac_py = os.environ.get('ISAAC_PYTHON') or find_isaac_python()
        if not isaac_py or not os.path.isfile(isaac_py):
            raise RuntimeError('Isaac Sim python not found (set ISAAC_PYTHON)')
        import robot_lab_isaac
        server = os.path.join(os.path.dirname(robot_lab_isaac.__file__), 'px4_isaac_server.py')
        shapes = world_shapes(world_path)
        self.world_shapes = len(shapes)
        fifo = os.path.join(tempfile.mkdtemp(prefix='px4_isaac_'), 'reply')
        os.mkfifo(fifo)
        env = dict(os.environ, PX4_ISAAC_REPLY_FIFO=fifo, ACCEPT_EULA='YES', OMNI_KIT_ACCEPT_EULA='YES')
        env['LD_PRELOAD'] = isaac_preload_libraries(isaac_py, env.get('LD_PRELOAD', ''))
        x, y, z = spawn
        log = open(log_path, 'w') if log_path else subprocess.DEVNULL
        self.proc = subprocess.Popen([isaac_py, '-u', server], stdin=subprocess.PIPE, stdout=log,
                                     stderr=subprocess.STDOUT, text=True, bufsize=1, env=env,
                                     cwd=os.path.dirname(server))   # in the plant's group: its stop reaches Kit
        self.proc.stdin.write(json.dumps(dict(world_shapes=shapes, spawn=[x, y, z + REST_HEIGHT_M], dt=DT,
                                              mass=MASS, inertia=list(INERTIA), boxes=BOXES)) + '\n')
        self.proc.stdin.flush()
        self.reply = open(fifo, 'r')                    # blocks until Kit has opened it
        ready = self.reply.readline()
        if not ready.startswith('ready'):
            raise RuntimeError('Isaac physics server did not start: %r' % ready)
        self.omega = np.zeros(4)
        self.command = np.zeros(4)
        self.armed = False
        self.time_us = 0
        self.rng = np.random.RandomState(seed)
        self.last_velocity = np.zeros(3)
        self.state = self._exchange(np.zeros(6))

    def _exchange(self, wrench):
        self.proc.stdin.write(' '.join('%.9g' % float(v) for v in wrench) + '\n')
        self.proc.stdin.flush()
        line = self.reply.readline()
        if not line:
            raise RuntimeError('Isaac physics server ended')
        return np.array([float(v) for v in line.split()])

    def pose(self):
        return self.state[:3].copy(), self.state[3:7].copy()      # Isaac quaternions are (w, x, y, z)

    def velocity(self):
        return self.state[7:10].copy()

    def body_rates(self):
        _, R = quat_rotate(self.state[3:7], np.zeros(3))
        return R.T @ self.state[10:13]

    def step(self):
        force, torque = self.rotor_wrench()
        self.state = self._exchange(np.concatenate([force, torque]))
        self.time_us += int(DT * 1e6)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world-sdf', default='', help='the map\'s SDF world (empty: a ground plane)')
    parser.add_argument('--spawn-x', type=float, default=0.)
    parser.add_argument('--spawn-y', type=float, default=0.)
    parser.add_argument('--spawn-z', type=float, default=0.)
    parser.add_argument('--ros', action='store_true', help='publish /px4/odometry_truth')
    parser.add_argument('--real-time', action='store_true', help='pace physics to wall time')
    parser.add_argument('--server-log', default='', help='Isaac physics server log file')
    args = parser.parse_args(argv)
    plant = IsaacPlant(args.world_sdf, (args.spawn_x, args.spawn_y, args.spawn_z), log_path=args.server_log or None)
    print('Isaac world: %d static shapes from %s' % (plant.world_shapes, args.world_sdf or 'a ground plane'), flush=True)
    try:
        run(args, plant, 'Isaac')
    finally:
        try:
            plant.proc.stdin.write('\n')
            plant.proc.stdin.close()
        except Exception:
            pass


if __name__ == '__main__':
    main()
