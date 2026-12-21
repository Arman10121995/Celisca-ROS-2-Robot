"""Shadow bench grasp on Isaac 6.0.1 without ROS (2026-12-21), for screening Isaac grasp candidates before lab cycles.

Built from hold_probe.py and r58-isaac-self-collision-2026-12-20/self_contact_probe.py: the bench URDF imported the
way the lab runtime does, the contract's drives with the declared isaac_joint_armature, the hand links' declared
friction 1 (min combine, as _apply_source_link_friction), the shadow_bench world's post and loose 30 mm, 100 g block
(friction 1), and the lab lift feedforward. Targets ramp at each joint's max_velocity at 60 Hz, as the ROS-side servo.
It reports, after each stage, the block pose, the fingertip body positions and every contact with the block.

usage: python.sh grasp_probe.py <urdf> <contract.json> <out.json> '<variant json>'
variant: {"candidates": [{"tag": name, "stages": [[{joint: target}, seconds], ...], "block_offset": [dx, dy, dz],
                          "release": true}, ...]}, each from Home with the block reset (written by grasp_variants.py
         with the system Python); with release the last three stages are set-down, open and raise
"""
import json, math, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
out = dict(variant=json.loads(sys.argv[4]))
TIPS = ('thdistal', 'ffdistal', 'mfdistal')
try:
    import numpy as np
    import isaacsim.core.utils.stage as stage_utils
    from isaacsim.asset.importer.urdf import URDFImporterConfig, URDFImporter
    from isaacsim.core.api import World
    from isaacsim.core.api.robots import Robot
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
    from isaacsim.core.utils.types import ArticulationAction
    from omni.physx import get_physx_interface, get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, PhysxSchema, Usd, UsdPhysics, UsdShade

    variant, contract = out['variant'], json.load(open(sys.argv[2]))
    dt = 1. / 60.
    stage_utils.create_new_stage()
    world = World(physics_dt=dt, stage_units_in_meters=1.0)
    world.scene.add_ground_plane()
    cfg = URDFImporterConfig(urdf_path=sys.argv[1])
    cfg.merge_fixed_joints, cfg.fix_base, cfg.collision_from_visuals, cfg.joint_drive_type = False, True, False, 'force'
    stage_utils.add_reference_to_stage(URDFImporter(cfg).import_urdf(), '/World/hand')
    stage = stage_utils.get_current_stage()
    root = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)][0]
    joints, armature = contract['joints'], contract.get('isaac_joint_armature', {})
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
        if name in armature:
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr().Set(float(armature[name]))
    # The hand's declared friction (gazebo <mu1> 1 on every hand link), min combine, on every hand collider.
    hand_material = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/hand')
    api = UsdPhysics.MaterialAPI.Apply(hand_material.GetPrim())
    api.CreateStaticFrictionAttr(1.); api.CreateDynamicFrictionAttr(1.); api.CreateRestitutionAttr(0.)
    PhysxSchema.PhysxMaterialAPI.Apply(hand_material.GetPrim()).CreateFrictionCombineModeAttr('min')
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            target = prim
            while target.IsInstanceProxy():
                target = target.GetParent()
            UsdShade.MaterialBindingAPI.Apply(target).Bind(hand_material, UsdShade.Tokens.strongerThanDescendants, 'physics')
    bodies, paths = {}, {}
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
            bodies[PhysicsSchemaTools.sdfPathToInt(prim.GetPath())] = prim.GetName()
            paths[prim.GetName()] = str(prim.GetPath())
    # shadow_bench.world: a 12 mm post 0.2167 m tall at (0.361, 0.02), on it a loose 30 mm, 100 g block, friction 1.
    material = PhysicsMaterial('/World/Materials/bench', static_friction=1., dynamic_friction=1., restitution=0.)
    post = FixedCuboid('/World/block_post', position=np.array([.361, .02, .10835]), scale=np.array([.012, .012, .2167]),
                       size=1., physics_material=material)
    block = DynamicCuboid('/World/grasp_block', position=np.array([.361, .02, .2317]), scale=np.array([.03, .03, .03]),
                          size=1., mass=.1, physics_material=material)
    for name, prim in (('block_post', post.prim), ('grasp_block', block.prim)):
        PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.)
        bodies[PhysicsSchemaTools.sdfPathToInt(prim.GetPath())] = name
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
    targets = dict(home)
    # The lab's lift feedforward: the carried subtree's weight, the lift's force cap reduced by it.
    import xml.etree.ElementTree as ET
    tree = ET.parse(sys.argv[1]).getroot()
    children = {}
    for j in tree.findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j.find('child').get('link'))
    masses = {l.get('name'): float(l.find('inertial/mass').get('value')) if l.find('inertial/mass') is not None else 0.
              for l in tree.findall('link')}
    carried, stack = 0., ['hand_carriage']
    while stack:
        link = stack.pop(); carried += masses.get(link, 0.); stack.extend(children.get(link, []))
    lift_ff, lift_index = carried*9.81, names.index('hand_lift')
    robot.get_articulation_controller().set_max_efforts(
        np.array([joints['hand_lift']['effort']-lift_ff]), joint_indices=np.array([lift_index]))
    simulation = get_physx_simulation_interface()

    def tips():
        return {n: [round(float(v), 4) for v in get_physx_interface().get_rigidbody_transformation(paths[n])['position']]
                for n in TIPS}

    def block_state():
        position, orientation = block.get_world_pose()
        w = float(orientation[0])
        return [round(float(v), 4) for v in position], round(2*math.acos(min(1., abs(w))), 4)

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
                if a not in bodies or b not in bodies or 'grasp_block' not in (bodies[a], bodies[b]):
                    continue
                key = bodies[b] if bodies[a] == 'grasp_block' else bodies[a]
                rows = data[header.contact_data_offset:header.contact_data_offset+header.num_contact_data]
                force = sum(float(np.linalg.norm([r.impulse[0], r.impulse[1], r.impulse[2]])) for r in rows)/dt
                entry = pairs.setdefault(key, dict(first_s=round(t, 3), steps=0, peak_n=0., last_n=0.))
                entry['steps'] += 1
                entry['peak_n'] = round(max(entry['peak_n'], force), 3)
                entry['last_n'] = round(force, 3)
                if len(rows):
                    entry['point'] = [round(float(v), 4) for v in rows[0].position]
        position, tilt = block_state()
        q = dict(zip(names, (float(v) for v in robot.get_joint_positions())))
        return dict(goal=goal, seconds=seconds, block=position, tilt=tilt, tips=tips(),
                    measured={n: round(q[n], 4) for n in goal}, contacts=pairs)

    out['candidates'] = []
    for candidate in variant['candidates']:
        # Each candidate from the same start: the world (block) and the hand back at Home.
        world.reset()
        robot.set_joint_positions(np.array([home[n] for n in names]))
        offset = np.array(candidate.get('block_offset', [0., 0., 0.]), dtype=float)
        block.set_world_pose(position=np.array([.361, .02, .2317])+offset, orientation=np.array([1., 0., 0., 0.]))
        targets.clear(); targets.update(home)
        result = dict(tag=candidate['tag'], start=dict(block=block_state()[0], tips=tips()))
        try:
            result['stages'] = [run({}, 1.)] + [run(goal, seconds) for goal, seconds in candidate['stages']]
            stages = result['stages']
            lifted = [i for i, stage in enumerate(stages) if stage['goal'].get('hand_lift') == .05]
            if lifted:
                held = stages[lifted[0]+1]
                result['rise_m'] = round(held['block'][2]-result['start']['block'][2], 4)
                result['hold_tilt_rad'] = held['tilt']
            if candidate.get('release'):
                # Block motion from the set-down (before the open) to the end, as hand_cycle.py's release motion.
                down, end = stages[-3]['block'], stages[-1]['block']
                result['release_motion_m'] = round(float(np.linalg.norm(np.subtract(end, down))), 4)
                result['final_offset_m'] = round(float(np.linalg.norm(np.subtract(end, result['start']['block']))), 4)
        except Exception:
            import traceback
            result['error'] = traceback.format_exc()
        out['candidates'].append(result)
        open(sys.argv[3], 'w').write(json.dumps(out, indent=1))
except Exception:
    import traceback
    out['error'] = traceback.format_exc()
open(sys.argv[3], 'w').write(json.dumps(out, indent=1))
app.close()
