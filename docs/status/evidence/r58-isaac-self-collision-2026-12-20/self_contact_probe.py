"""Hand self-contact on Isaac 6.0.1, in the air (2026-12-20).

Imports a bench hand URDF the way the lab runtime does (URDFImporter, merge_fixed_joints False, fix_base, force
drives), authors the contract's position drives as _author_articulation_drives does, ramps each target at the
contract's max_velocity (the ROS-side servo slew) at the lab's 60 Hz physics rate, and reports the measured joints
after each stage and every contact between two of the hand's own bodies.

usage: python.sh self_contact_probe.py <urdf> <contract.json> <out.json> '<variant json>'
variant: {"self_collision": null | true | false,   null leaves the import as it is
          "stages": [[{joint: target}, seconds], ...],
          "world": false,                      true adds the leap_bench post and loose 40 mm block
          "root_position": [0, 0, 0.32]}       the root body (bench_post) pose the runtime sets from root_offsets
"""
import json, math, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
out = dict(variant=json.loads(sys.argv[4]))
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
    cfg = URDFImporterConfig(urdf_path=sys.argv[1])
    cfg.merge_fixed_joints, cfg.fix_base, cfg.collision_from_visuals, cfg.joint_drive_type = False, True, False, 'force'
    stage_utils.add_reference_to_stage(URDFImporter(cfg).import_urdf(), '/World/hand')
    stage = stage_utils.get_current_stage()
    roots = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    root = roots[0]
    physx = PhysxSchema.PhysxArticulationAPI(root)
    out['authored'] = dict(
        root=str(root.GetPath()), physx_api=root.HasAPI(PhysxSchema.PhysxArticulationAPI),
        physx_self_collisions=(physx.GetEnabledSelfCollisionsAttr().Get()
                               if root.HasAPI(PhysxSchema.PhysxArticulationAPI) and physx.GetEnabledSelfCollisionsAttr()
                               else None),
        newton_self_collision=(root.GetAttribute('newton:selfCollisionEnabled').Get()
                               if root.HasAttribute('newton:selfCollisionEnabled') else None))
    if variant.get('self_collision') is not None:
        PhysxSchema.PhysxArticulationAPI.Apply(root).CreateEnabledSelfCollisionsAttr().Set(bool(variant['self_collision']))
    joints = contract['joints']
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if name not in joints or prim.IsInstanceProxy():
            continue
        spec, linear = joints[name], prim.IsA(UsdPhysics.PrismaticJoint)
        scale = 1. if linear else math.pi/180.
        drive = UsdPhysics.DriveAPI.Apply(prim, 'linear' if linear else 'angular')
        (drive.GetTypeAttr() or drive.CreateTypeAttr()).Set('force')
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(spec['kp']*scale)
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(spec['kd']*scale)
        (drive.GetMaxForceAttr() or drive.CreateMaxForceAttr()).Set(spec['effort'])
    bodies = {}
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
            bodies[PhysicsSchemaTools.sdfPathToInt(prim.GetPath())] = prim.GetName()
    block = None
    if variant.get('world'):
        # leap_bench.world: a 12 mm post, 0.24016 m tall, and on it a 40 mm, 100 g block, friction 1.
        from isaacsim.core.api.materials import PhysicsMaterial
        from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
        material = PhysicsMaterial('/World/Materials/bench', static_friction=1., dynamic_friction=1., restitution=0.)
        post = FixedCuboid('/World/block_post', position=np.array([.063, .02, .12008]), scale=np.array([.012, .012, .24016]),
                           size=1., physics_material=material)
        block = DynamicCuboid('/World/grasp_block', position=np.array([.063, .02, .26016]), scale=np.array([.04, .04, .04]),
                              size=1., mass=.1, physics_material=material)
        for name, prim in (('block_post', post.prim), ('grasp_block', block.prim)):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
            bodies[PhysicsSchemaTools.sdfPathToInt(prim.GetPath())] = name
    hand = set(bodies.values())-{'block_post', 'grasp_block'}
    robot = Robot(prim_path=str(root.GetPath()), name='hand')
    world.scene.add(robot)
    world.reset()
    robot.initialize()
    root_position = np.array(variant.get('root_position', [0., 0., .32]), dtype=float)
    robot.set_world_pose(position=root_position, orientation=np.array([1., 0., 0., 0.]))
    robot.set_default_state(position=root_position, orientation=np.array([1., 0., 0., 0.]))
    out['root_body'] = list(robot._articulation_view.body_names)[0]
    names = list(robot.dof_names)
    home = {n: float(contract['home'].get(n, 0.)) for n in names}
    # Start at Home, as the runtime places the articulation before physics runs: reset again from Home defaults
    # (a first step at lift 0 would overlap the hand with the block and knock it off its post).
    robot.set_joints_default_state(positions=np.array([home[n] for n in names]))
    world.reset()
    robot.set_joint_positions(np.array([home[n] for n in names]))
    targets = dict(home)
    robot.apply_action(ArticulationAction(joint_positions=[targets[n] for n in names]))
    simulation = get_physx_simulation_interface()
    from omni.physx import get_physx_interface
    paths = {prim.GetName(): str(prim.GetPath()) for prim in Usd.PrimRange(root) if prim.HasAPI(UsdPhysics.RigidBodyAPI)}

    def link_positions():
        names_ = ('hand_carriage', 'palm_lower', 'fingertip', 'fingertip_2', 'thumb_fingertip', 'thumb_dip')
        return {n: [round(float(v), 4) for v in get_physx_interface().get_rigidbody_transformation(paths[n])['position']]
                for n in names_ if n in paths}

    # The lab's lift feedforward (urdf_articulation.gravity_feedforward through the runtime's effort budget): the
    # carried subtree's weight, with the drive's force cap reduced by it.
    import xml.etree.ElementTree as ET
    tree = ET.parse(sys.argv[1]).getroot()
    lift = [j for j in tree.findall('joint') if j.get('type') == 'prismatic'][0]
    children = {}
    for j in tree.findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j.find('child').get('link'))
    masses = {l.get('name'): float(l.find('inertial/mass').get('value')) if l.find('inertial/mass') is not None else 0.
              for l in tree.findall('link')}
    carried, stack = 0., [lift.find('child').get('link')]
    while stack:
        link = stack.pop(); carried += masses.get(link, 0.); stack.extend(children.get(link, []))
    lift_ff = carried*9.81 if variant.get('lift_feedforward', True) else 0.
    lift_index = names.index(lift.get('name'))
    out['lift_feedforward_n'] = round(lift_ff, 4)
    robot.get_articulation_controller().set_max_efforts(
        np.array([joints[lift.get('name')]['effort']-lift_ff]), joint_indices=np.array([lift_index]))

    def measured():
        return dict(zip(names, (float(v) for v in robot.get_joint_positions())))

    def run(goal, seconds):
        pairs, t = {}, 0.
        while t < seconds:
            for n, value in goal.items():
                step = joints[n]['max_velocity']*dt
                targets[n] += max(-step, min(step, value-targets[n]))
            robot.apply_action(ArticulationAction(joint_positions=[targets[n] for n in names]))
            robot.set_joint_efforts(np.array([lift_ff]), joint_indices=np.array([lift_index]))
            world.step(render=False)
            t += dt
            headers, data = simulation.get_contact_report()
            for header in headers:
                a, b = int(header.actor0), int(header.actor1)
                if a not in bodies or b not in bodies or not (bodies[a] in hand or bodies[b] in hand):
                    continue
                key = '|'.join(sorted((bodies[a], bodies[b])))
                rows = data[header.contact_data_offset:header.contact_data_offset+header.num_contact_data]
                force = sum(float(np.linalg.norm([r.impulse[0], r.impulse[1], r.impulse[2]])) for r in rows)/dt
                entry = pairs.setdefault(key, dict(first_s=round(t, 3), steps=0, peak_n=0.))
                entry['steps'] += 1
                if force > entry['peak_n'] or 'point' not in entry:
                    entry['point'] = [round(float(v), 4) for v in rows[0].position] if len(rows) else None
                    entry['separation'] = round(float(rows[0].separation), 4) if len(rows) else None
                entry['peak_n'] = round(max(entry['peak_n'], force), 4)
        return dict(goal=goal, seconds=seconds, measured={n: round(v, 4) for n, v in measured().items()},
                    links=link_positions(),
                    **({'block': [round(float(v), 4) for v in block.get_world_pose()[0]]} if block is not None else {}),
                    contacts=dict(sorted(pairs.items(), key=lambda kv: -kv[1]['peak_n'])))

    out['start'] = dict(measured={n: round(v, 4) for n, v in measured().items() if n == 'hand_lift'}, links=link_positions())
    out['stages'] = [run({}, 2.)]
    for goal, seconds in variant['stages']:
        out['stages'].append(run(goal, seconds))
except Exception:
    import traceback
    out['error'] = traceback.format_exc()
open(sys.argv[3], 'w').write(json.dumps(out, indent=1))
app.close()
