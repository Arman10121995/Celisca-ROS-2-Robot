"""One planned move per arm and compound part: does the hand clear the foot?"""
import sys, math, random, time
from pathlib import Path
import numpy as np
from robot_lab_mujoco.arm_pick_place import ArmScene, ArmSpec, Box, CompoundPayload, MeshObstacle, PlanningError, plan_pick_place
from robot_lab_utils.installed_assets import installed_profiles
from robot_lab_utils.urdf_articulation import grip_aperture_samples
from robot_lab_adapter.legged_training import _package_map
from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
from robot_lab_utils.sdf_world import extract_dynamic_bodies, extract_static_shapes, uri_resolver
MAPS=Path('src/robot_lab_maps/maps'); N=int(sys.argv[1]); SPREAD=float(sys.argv[2]); robots=sys.argv[3].split(',')
WORLDS=sys.argv[4].split(',') if len(sys.argv)>4 else ['arm_pick_place_compound','arm_pick_place_compound_mesh','arm_pick_place_compound_arch','arm_pick_place_offset']
def part(world):
    b=extract_dynamic_bodies(world,resolve_mesh=uri_resolver())[0]; ps=[]
    for s in b['shapes']:
        n=s.get('collision_name',b['name'])
        if s['type']=='mesh': ps.append(MeshObstacle.from_sdf(n,s)); continue
        z=list(s['size']); z=[2*z[0],2*z[0],z[1]] if s['type']=='cylinder' else z
        ps.append(Box(n,s['position'],s['orientation'],z,s['type']))
    i=[k for k,p in enumerate(ps) if p.name=='pinch_post']; assert len(i)==1,[p.name for p in ps]
    o=CompoundPayload(b['name'],b['position'],b['orientation'],(),'compound',parts=tuple(ps),grasp_index=i[0])
    o.size=[o.half_extent(a)+o.half_extent(-a) for a in np.eye(3)]; return o
for r in robots:
    p=installed_profiles('robots')[r]; urdf=Path(p['xacro']).read_text(); c=p['pick_place']; spec=ArmSpec.from_config(c)
    if c.get('grip_aperture_close'): spec.aperture=grip_aperture_samples(p['articulation'],spec.finger_joints[0])
    mjcf=_build_mjcf_from_urdf(urdf,_package_map(urdf),robot_name='r')
    home={n:p['articulation']['home'][n] for n in spec.arm_joints}
    base=(.07,.12,0.,0.) if r=='asset_yumi' else (0.,0.,0.,0.)
    for w in WORLDS:
        path=str(MAPS/w/'worlds'/f'{w}.world'); obj=part(path)
        sh,_=extract_static_shapes(path,lambda u,b: '',exclude_dynamic=True)
        obs=[Box(s['model'],s['position'],s['orientation'],s['size']) for s in sh if s['type']=='box']
        scene=ArmScene(mjcf,spec,obs,obj,base=base,held={k:v for k,v in p['articulation']['home'].items() if k not in home and k not in spec.finger_joints}); rng=random.Random(1); cur=dict(home); ok=0; notes=[]; raises=[]; t=time.time()
        for k in range(N):
            sup=scene.obstacles[('place_table','pickup_table')[k%2]]
            d=[rng.uniform(-SPREAD,SPREAD) for _ in range(2)]; turn=rng.uniform(-math.pi/4,math.pi/4)
            if N==1: d,turn=[0,0],0.
            try:
                pl=plan_pick_place(scene,cur,obj,sup,seeds=[home],place_xy=[sup.position[0]+d[0],sup.position[1]+d[1]],turn=turn)
                ok+=1; raises.append(round(1000*(pl['grasp_point'][2]-obj.grasp_primitive().position[2]-spec.reach_at(pl['grasp_width_m'])),1))
                obj=obj.at_pose(pl['place_centre'],pl['place_orientation']); cur=pl['stages'][-1]['waypoints'][-1]
            except PlanningError as e: notes.append('%d: %s'%(k+1,str(e)[:170])); scene.detach()
        print(r,w,'%d/%d'%(ok,N),'raise mm',raises,notes,'%.0f s'%(time.time()-t),flush=True)
