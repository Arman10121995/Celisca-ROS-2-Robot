"""Isaac Sim physics for the PX4 Iris plant (V5): one rigid body in the map, stepped on request.

Runs under Isaac Sim's own Python (``python.sh``), started by
``robot_lab_adapter.px4_isaac_plant``, which keeps PX4's simulator interface,
the rotor model and the sensors (shared with the MuJoCo and PyBullet plants).

Protocol:

- stdin, first line: JSON ``{world_shapes, spawn: [x, y, z], dt, mass,
  inertia: [ixx, iyy, izz], boxes: [[hx, hy, hz, cx, cy, cz], ...]}``. The
  world shapes are the spawner's static records (``_add_world_shapes``).
- reply FIFO (path ``PX4_ISAAC_REPLY_FIFO``; Kit takes over its own stdout,
  as the runtime's event FIFO notes): ``ready <shapes>``, then one state line
  per request.
- each further stdin line: ``fx fy fz tx ty tz`` (world-frame force at the
  centre of mass and torque). The server applies them for one physics step,
  steps, and replies ``x y z qw qx qy qz vx vy vz wx wy wz`` (world frame).
- an empty line or EOF ends the run.
"""
import json
import os
import sys


def main():
    cfg = json.loads(sys.stdin.readline())
    reply = open(os.environ['PX4_ISAAC_REPLY_FIFO'], 'w', buffering=1)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    try:
        serve(cfg, reply)
    finally:
        del app
        os._exit(0)        # Kit teardown can hang on ARM; the run is over (as isaac_runtime)


def serve(cfg, reply):
    import numpy as np
    import isaacsim.core.utils.stage as stage_utils
    from isaacsim.core.api import World
    from isaacsim.core.prims import RigidPrim
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import isaac_runtime

    dt = float(cfg['dt'])
    stage_utils.create_new_stage()
    stage = stage_utils.get_current_stage()
    shapes = cfg.get('world_shapes') or []
    if shapes:
        isaac_runtime._add_world_shapes(stage, shapes)
    world = World(physics_dt=dt, rendering_dt=dt, stage_units_in_meters=1.0)
    try:
        world.scene.add_ground_plane()
    except Exception:
        pass
    # The vehicle: one rigid body with the MuJoCo plant's mass, inertia and boxes.
    path = '/World/px4_vehicle'
    body = UsdGeom.Xform.Define(stage, path)
    x, y, z = (float(v) for v in cfg['spawn'])
    body.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    body.AddOrientOp().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    prim = body.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(float(cfg['mass']))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*(float(v) for v in cfg['inertia'])))
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.0))
    # Friction 1 on the vehicle with the max combine, as the other plants grip (PyBullet multiplies).
    material = UsdShade.Material.Define(stage, path + '/grip')
    physics_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics_material.CreateStaticFrictionAttr(1.0)
    physics_material.CreateDynamicFrictionAttr(1.0)
    physics_material.CreateRestitutionAttr(0.0)
    from pxr import PhysxSchema
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr('max')
    for index, (hx, hy, hz, cx, cy, cz) in enumerate(cfg['boxes']):
        cube = UsdGeom.Cube.Define(stage, '%s/box_%d' % (path, index))
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(cx, cy, cz))
        cube.AddScaleOp().Set(Gf.Vec3f(2 * hx, 2 * hy, 2 * hz))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(
            material, UsdShade.Tokens.weakerThanDescendants, 'physics')
    world.reset()
    view = RigidPrim(path)
    view.initialize()
    world.step(render=False)
    reply.write('ready %d\n' % len(shapes))

    def state():
        positions, orientations = view.get_world_poses()
        velocities = view.get_velocities()
        values = list(positions[0]) + list(orientations[0]) + list(velocities[0])
        return ' '.join('%.9g' % float(v) for v in values)

    while True:
        line = sys.stdin.readline()
        if not line.strip():
            break
        wrench = np.array([float(v) for v in line.split()], dtype=np.float32).reshape(1, 6)
        view.apply_forces_and_torques_at_pos(forces=wrench[:, :3], torques=wrench[:, 3:], is_global=True)
        world.step(render=False)
        reply.write(state() + '\n')


if __name__ == '__main__':
    main()
