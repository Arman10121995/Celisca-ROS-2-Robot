"""PX4 SITL flying a PyBullet quadrotor through PX4's simulator interface (ROADMAP R5.11, V5).

The MuJoCo plant (``px4_mujoco_plant``) with PyBullet physics: the same
Iris-class vehicle, rotor and motor model, sensors, GPS, MAVLink lockstep and
``/px4/odometry_truth``. The world is the map's SDF collision geometry, read
with ``robot_lab_utils.sdf_world`` as the PyBullet robot bridge reads it:
primitives, static meshes as concave triangle meshes and heightmaps as their
own grid. Bullet integrates the body at the plant's DT with the rotor wrench
applied in the world frame.
"""
import argparse
import os

import numpy as np

# Bullet multiplies the two surfaces' friction coefficients (default 0.5
# each, so 0.25): an Iris touching down on a 12 deg hillside slid 1.5 m and
# rolled over (2026-12-07). 1.0 on both sides gives MuJoCo's and Gazebo's 1.
FRICTION = 1.0

from robot_lab_adapter.px4_mujoco_plant import DT, INERTIA, MASS, REST_HEIGHT_M, Plant, run


def _xyzw(q_wxyz):
    w, x, y, z = q_wxyz
    return [x, y, z, w]


def load_world(p, client, world_path):
    """Static collision geometry of an SDF world; returns the number of shapes created."""
    from robot_lab_utils.sdf_world import extract_static_shapes, uri_resolver
    if not world_path:
        plane = p.createMultiBody(0, p.createCollisionShape(p.GEOM_PLANE, physicsClientId=client), physicsClientId=client)
        p.changeDynamics(plane, -1, lateralFriction=FRICTION, physicsClientId=client)
        return 1
    model_dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory
        model_dirs.append(os.path.join(get_package_share_directory('robot_lab_models'), 'models'))
        share = get_package_share_directory
    except Exception:
        share = None
    shapes, _ = extract_static_shapes(world_path, uri_resolver(model_dirs, share), exclude_dynamic=True)
    created = 0
    for shape in shapes:
        kind, size = shape['type'], shape.get('size') or []
        frame = dict(basePosition=list(shape['position']), baseOrientation=_xyzw(shape['orientation']))
        if kind == 'box':
            collision = p.createCollisionShape(p.GEOM_BOX, halfExtents=[max(v, 1e-6) / 2 for v in size],
                                               physicsClientId=client)
        elif kind == 'sphere':
            collision = p.createCollisionShape(p.GEOM_SPHERE, radius=size[0], physicsClientId=client)
        elif kind == 'cylinder':
            collision = p.createCollisionShape(p.GEOM_CYLINDER, radius=size[0], height=size[1], physicsClientId=client)
        elif kind == 'plane':
            collision = p.createCollisionShape(p.GEOM_PLANE, physicsClientId=client)
        elif kind == 'heightmap':
            from robot_lab_utils.heightfield import heightfield_grid
            vertices, faces = heightfield_grid(shape)
            collision = p.createCollisionShape(p.GEOM_MESH, vertices=vertices.tolist(), indices=faces.ravel().tolist(),
                                               flags=p.GEOM_FORCE_CONCAVE_TRIMESH, physicsClientId=client)
        elif kind == 'mesh' and shape['mesh'].lower().endswith(('.obj', '.stl')):
            collision = p.createCollisionShape(p.GEOM_MESH, fileName=shape['mesh'], meshScale=list(shape['scale']),
                                               flags=p.GEOM_FORCE_CONCAVE_TRIMESH, physicsClientId=client)
        else:
            continue
        if collision >= 0:
            body = p.createMultiBody(0, collision, physicsClientId=client, **frame)
            p.changeDynamics(body, -1, lateralFriction=FRICTION, physicsClientId=client)
            created += 1
    return created


class PyBulletPlant(Plant):
    """Plant with PyBullet physics; the MuJoCo Plant's rotors, sensors and GPS."""

    def __init__(self, world_path, spawn, seed=0):
        import pybullet as p
        self.p = p
        self.client = p.connect(p.DIRECT)
        p.setGravity(0, 0, -9.81, physicsClientId=self.client)
        p.setTimeStep(DT, physicsClientId=self.client)
        self.world_shapes = load_world(p, self.client, world_path)
        x, y, z = spawn
        # The MuJoCo plant's frame and gear boxes.
        self.body = p.createMultiBody(MASS, p.createCollisionShapeArray(
            shapeTypes=[p.GEOM_BOX, p.GEOM_BOX], halfExtents=[[.18, .18, .04], [.12, .12, .11]],
            collisionFramePositions=[[0, 0, 0], [0, 0, -.13]], physicsClientId=self.client),
            basePosition=[x, y, z + REST_HEIGHT_M], physicsClientId=self.client)
        p.changeDynamics(self.body, -1, localInertiaDiagonal=list(INERTIA), linearDamping=0., angularDamping=0.,
                         lateralFriction=FRICTION, physicsClientId=self.client)
        self.omega = np.zeros(4)
        self.command = np.zeros(4)
        self.armed = False
        self.time_us = 0
        self.rng = np.random.RandomState(seed)
        self.last_velocity = np.zeros(3)

    def pose(self):
        position, (x, y, z, w) = self.p.getBasePositionAndOrientation(self.body, physicsClientId=self.client)
        return np.array(position), np.array([w, x, y, z])

    def velocity(self):
        return np.array(self.p.getBaseVelocity(self.body, physicsClientId=self.client)[0])

    def body_rates(self):
        from robot_lab_adapter.px4_mujoco_plant import quat_rotate
        _, q = self.pose()
        _, R = quat_rotate(q, np.zeros(3))
        return R.T @ np.array(self.p.getBaseVelocity(self.body, physicsClientId=self.client)[1])

    def step(self):
        force, torque = self.rotor_wrench()
        position, _ = self.pose()
        p = self.p
        p.applyExternalForce(self.body, -1, force.tolist(), position.tolist(), p.WORLD_FRAME, physicsClientId=self.client)
        p.applyExternalTorque(self.body, -1, torque.tolist(), p.WORLD_FRAME, physicsClientId=self.client)
        p.stepSimulation(physicsClientId=self.client)
        self.time_us += int(DT * 1e6)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world-sdf', default='', help='the map\'s SDF world (empty: a ground plane)')
    parser.add_argument('--spawn-x', type=float, default=0.)
    parser.add_argument('--spawn-y', type=float, default=0.)
    parser.add_argument('--spawn-z', type=float, default=0.)
    parser.add_argument('--ros', action='store_true', help='publish /px4/odometry_truth')
    parser.add_argument('--real-time', action='store_true', help='pace physics to wall time')
    args = parser.parse_args(argv)
    plant = PyBulletPlant(args.world_sdf, (args.spawn_x, args.spawn_y, args.spawn_z))
    print('PyBullet world: %d static shapes from %s' % (plant.world_shapes, args.world_sdf or 'a ground plane'),
          flush=True)
    run(args, plant, 'PyBullet')


if __name__ == '__main__':
    main()
