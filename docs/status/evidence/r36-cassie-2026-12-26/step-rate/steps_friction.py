"""Tracking, then stops, reversals and long runs inside the command limits, for one step rate."""
# friction stage only; the floor has priority so its friction is the one in force
import math, sys, yaml, mujoco, numpy as np
from pathlib import Path
W='/workspace/molar/ros_ws/bumperbot_ws/'; sys.path[:0]=[W+'src/robot_lab_mujoco/python',W+'src/robot_lab_utils']
from robot_lab_mujoco.cassie_policy import NativeCassiePolicy, heading_of
src=Path(sys.argv[1]); step=float(sys.argv[2])
c=yaml.safe_load(src.read_text()); native=Path(c['native_model']); c['gait']['step']=step; f=Path(sys.argv[3])/('s%s.yaml'%step); f.write_text(yaml.safe_dump(c))
def model(mu):
    s=mujoco.MjSpec.from_file(str(native)); s.worldbody.add_geom(name='floor',type=mujoco.mjtGeom.mjGEOM_PLANE,size=[0,0,.05],friction=[mu,.005,.0001],contype=1,conaffinity=1,condim=3,priority=1); return s.compile()
def run(m,plan,end):
    """plan: [(time, vx, wz)]; mean velocity over the last 3 s, or the fall time."""
    d=mujoco.MjData(m); k=NativeCassiePolicy(m,d,f,native); mujoco.mj_resetDataKeyframe(m,d,0); mujoco.mj_forward(m,d); rec=[]
    for i in range(round(end/.0005)):
        t=i*.0005
        if i%40==0:
            _,vx,wz=[p for p in plan if p[0]<=t][-1]; k.receive(vx,0,wz)
        k.before_step(); mujoco.mj_step(m,d); k.after_step()
        if k.fault: return 'fall %.1f'%t
        if t>end-3: y=heading_of(d.qpos[3:7]); v=d.qvel; rec.append([math.cos(y)*v[0]+math.sin(y)*v[1],-math.sin(y)*v[0]+math.cos(y)*v[1],v[5]])
    return np.mean(rec,0).round(3).tolist()
cmds=[(0,0),(.5,0),(1,0),(-.3,0),(0,.4),(.5,.4),(1,.4)]
for mu in (.3,.5,.7,1.):
    q=model(mu); d=mujoco.MjData(q); mujoco.mj_resetDataKeyframe(q,d,0)
    for _ in range(400): mujoco.mj_step(q,d)
    print(step,'floor',mu,'in force',{round(float(d.contact[k].friction[0]),2) for k in range(d.ncon)},flush=True)
    for vx,wz in cmds:
        walk=run(q,[(0,0,0),(2,vx,wz)],12); r=[run(q,[(0,0,0),(2,vx,wz),(6+h*.1,0,0)],12) for h in range(4)]
        print(step,'friction',mu,(vx,wz),'walk',walk,'stop %d/4'%sum(not isinstance(x,str) for x in r),flush=True)
