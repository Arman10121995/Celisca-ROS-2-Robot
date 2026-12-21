"""Shadow bench hand holding Home on Isaac 6.0.1, in the air (2026-12-21).

Adapted from r58-isaac-self-collision-2026-12-20/self_contact_probe.py: imports the bench URDF the way the lab runtime
does (URDFImporter, merge_fixed_joints False, fix_base, force drives), authors the contract's position drives as
_author_articulation_drives does and holds Home at the lab's 60 Hz physics rate. It reports what the importer
authored on a few joints and links, the joints every 0.1 s, the drive efforts and every contact between two of the
hand's own bodies, so one variant at a time can be removed as the cause of the Home offset seen in the lab
(FFJ2 0.286 rad, THJ4 0.247, WRJ1 0.036 before any command).

usage: python.sh hold_probe.py <urdf> <contract.json> <out.json> '<variant json>'
variant: {"self_collision": null | true | false,  null leaves the import as it is
          "gravity": true,                      false sets the scene's gravity to zero
          "solver": null | [position, velocity], the articulation's solver iteration counts
          "armature": null | value,             PhysX joint armature on every revolute joint (kg m^2)
          "max_joint_velocity": null | value,   PhysX maxJointVelocity on every revolute joint (deg/s, as authored)
          "seconds": 4}
"""
import json, math, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
out = dict(variant=json.loads(sys.argv[4]))
WATCH = ('FFJ1', 'FFJ2', 'FFJ3', 'MFJ2', 'LFJ3', 'LFJ5', 'THJ4', 'THJ1', 'WRJ1', 'WRJ2')
LINKS = ('palm', 'ffproximal', 'ffmiddle', 'ffdistal', 'thdistal')
try:
    import numpy as np
    import isaacsim.core.utils.stage as stage_utils
    from isaacsim.asset.importer.urdf import URDFImporterConfig, URDFImporter
    from isaacsim.core.api import World
    from isaacsim.core.api.robots import Robot
    from isaacsim.core.utils.types import ArticulationAction
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, PhysxSchema, Usd, UsdPhysics

    variant, contract = out['variant'], json.load(open(sys.argv[2]))
    dt = 1. / 60.
    stage_utils.create_new_stage()
    world = World(physics_dt=dt, stage_units_in_meters=1.0)
    world.scene.add_ground_plane()
    if variant.get('gravity', True) is False:
        world.get_physics_context().set_gravity(0.)
    cfg = URDFImporterConfig(urdf_path=sys.argv[1])
    cfg.merge_fixed_joints, cfg.fix_base, cfg.collision_from_visuals, cfg.joint_drive_type = False, True, False, 'force'
    stage_utils.add_reference_to_stage(URDFImporter(cfg).import_urdf(), '/World/hand')
    stage = stage_utils.get_current_stage()
    root = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)][0]
    physx = PhysxSchema.PhysxArticulationAPI(root)

    def attr(prim, name):
        a = prim.GetAttribute(name)
        return a.Get() if a and a.HasAuthoredValue() else None

    out['authored_root'] = {a.GetName(): str(a.Get()) for a in root.GetAttributes()
                            if a.HasAuthoredValue() and ('physx' in a.GetName() or 'newton' in a.GetName())}
    if variant.get('self_collision') is not None:
        PhysxSchema.PhysxArticulationAPI.Apply(root).CreateEnabledSelfCollisionsAttr().Set(bool(variant['self_collision']))
    if variant.get('solver'):
        api = PhysxSchema.PhysxArticulationAPI.Apply(root)
        api.CreateSolverPositionIterationCountAttr().Set(int(variant['solver'][0]))
        api.CreateSolverVelocityIterationCountAttr().Set(int(variant['solver'][1]))
    joints = contract['joints']
    out['authored_joints'], out['authored_links'] = {}, {}
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if prim.IsInstanceProxy():
            continue
        if name in LINKS and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            out['authored_links'][name] = {a.GetName(): str(a.Get()) for a in prim.GetAttributes()
                                           if a.HasAuthoredValue() and ('mass' in a.GetName().lower()
                                                                        or 'inertia' in a.GetName().lower()
                                                                        or 'physx' in a.GetName())}
        if name not in joints:
            continue
        spec, linear = joints[name], prim.IsA(UsdPhysics.PrismaticJoint)
        if name in WATCH:
            out['authored_joints'][name] = {a.GetName(): str(a.Get()) for a in prim.GetAttributes()
                                            if a.HasAuthoredValue() and not a.GetName().startswith('physics:local')}
        scale = 1. if linear else math.pi/180.
        drive = UsdPhysics.DriveAPI.Apply(prim, 'linear' if linear else 'angular')
        (drive.GetTypeAttr() or drive.CreateTypeAttr()).Set('force')
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(spec['kp']*scale)
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(spec['kd']*scale)
        (drive.GetMaxForceAttr() or drive.CreateMaxForceAttr()).Set(spec['effort'])
        if not linear and variant.get('armature') is not None:
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr().Set(float(variant['armature']))
        if not linear and variant.get('max_joint_velocity') is not None:
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateMaxJointVelocityAttr().Set(float(variant['max_joint_velocity']))
    out['authored_root_after'] = {a.GetName(): str(a.Get()) for a in root.GetAttributes()
                                  if a.HasAuthoredValue() and 'physx' in a.GetName()}
    bodies = {}
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
            bodies[PhysicsSchemaTools.sdfPathToInt(prim.GetPath())] = prim.GetName()
    robot = Robot(prim_path=str(root.GetPath()), name='hand')
    world.scene.add(robot)
    world.reset()
    robot.initialize()
    root_position = np.array([0., 0., .32])
    robot.set_world_pose(position=root_position, orientation=np.array([1., 0., 0., 0.]))
    robot.set_default_state(position=root_position, orientation=np.array([1., 0., 0., 0.]))
    names = list(robot.dof_names)
    home = {n: float(contract['home'].get(n, 0.)) for n in names}
    robot.set_joints_default_state(positions=np.array([home[n] for n in names]))
    world.reset()
    robot.set_joint_positions(np.array([home[n] for n in names]))
    robot.apply_action(ArticulationAction(joint_positions=[home[n] for n in names]))
    view = robot._articulation_view
    # Each live value separately (the first screen's base run lost them all to one missing getter).
    out['view'], out['view_errors'] = {}, {}
    for key, read, keys in (('stiffness', lambda: view.get_gains()[0][0], names),
                            ('damping', lambda: view.get_gains()[1][0], names),
                            ('max_efforts', lambda: view.get_max_efforts()[0], names),
                            ('armatures', lambda: view.get_armatures()[0], names),
                            ('friction', lambda: view.get_friction_coefficients()[0], names),
                            ('max_velocities', lambda: view.get_joint_max_velocities()[0], names),
                            ('masses', lambda: view.get_body_masses()[0], list(view.body_names)),
                            ('solver', lambda: [view.get_solver_position_iteration_counts()[0],
                                                view.get_solver_velocity_iteration_counts()[0]], ('position', 'velocity'))):
        try:
            values = dict(zip(keys, (round(float(v), 6) for v in read())))
            out['view'][key] = {n: v for n, v in values.items() if n in WATCH or n in LINKS or key == 'solver'}
        except Exception as exc:
            out['view_errors'][key] = repr(exc)
    simulation = get_physx_simulation_interface()
    samples, pairs, t, seconds = [], {}, 0., float(variant.get('seconds', 4.))
    step = 0
    while t < seconds:
        robot.apply_action(ArticulationAction(joint_positions=[home[n] for n in names]))
        world.step(render=False)
        t += dt
        step += 1
        headers, data = simulation.get_contact_report()
        for header in headers:
            a, b = int(header.actor0), int(header.actor1)
            if a not in bodies or b not in bodies:
                continue
            key = '|'.join(sorted((bodies[a], bodies[b])))
            rows = data[header.contact_data_offset:header.contact_data_offset+header.num_contact_data]
            force = sum(float(np.linalg.norm([r.impulse[0], r.impulse[1], r.impulse[2]])) for r in rows)/dt
            entry = pairs.setdefault(key, dict(first_s=round(t, 3), steps=0, peak_n=0.))
            entry['steps'] += 1
            entry['peak_n'] = round(max(entry['peak_n'], force), 4)
        if step % 6 == 0 or step <= 3:
            q = dict(zip(names, (float(v) for v in robot.get_joint_positions())))
            row = dict(t=round(t, 3), q={n: round(q[n], 4) for n in WATCH})
            try:
                e = dict(zip(names, (float(v) for v in robot.get_measured_joint_efforts())))
                row['effort'] = {n: round(e[n], 4) for n in WATCH}
            except Exception as exc:
                row['effort_error'] = repr(exc)
            samples.append(row)
    out['samples'] = samples
    out['contacts'] = dict(sorted(pairs.items(), key=lambda kv: -kv[1]['peak_n']))
    out['final'] = {n: round(float(v), 4) for n, v in zip(names, robot.get_joint_positions())}
except Exception:
    import traceback
    out['error'] = traceback.format_exc()
open(sys.argv[3], 'w').write(json.dumps(out, indent=1))
app.close()
