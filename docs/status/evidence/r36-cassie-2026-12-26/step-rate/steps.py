"""Tracking, then stops, reversals and long runs inside the command limits, for one step rate."""
import math, sys, yaml, mujoco, numpy as np
from pathlib import Path
W='/workspace/molar/ros_ws/bumperbot_ws/'; sys.path[:0]=[W+'src/robot_lab_mujoco/python',W+'src/robot_lab_utils']
from robot_lab_mujoco.cassie_policy import NativeCassiePolicy, heading_of
src=Path(sys.argv[1]); step=float(sys.argv[2])
c=yaml.safe_load(src.read_text()); native=Path(c['native_model']); c['gait']['step']=step; f=Path(sys.argv[3])/('s%s.yaml'%step); f.write_text(yaml.safe_dump(c))
def model(mu):
    s=mujoco.MjSpec.from_file(str(native)); s.worldbody.add_geom(name='floor',type=mujoco.mjtGeom.mjGEOM_PLANE,size=[0,0,.05],friction=[mu,.005,.0001],contype=1,conaffinity=1,condim=3); return s.compile()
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
m=model(1.)
cmds=[(0,0),(.12,0),(.25,0),(.5,0),(1,0),(-.25,0),(-.3,0),(0,.4),(0,-.4),(.5,.4),(.5,-.4),(1,.4),(1,-.4),(-.3,.4),(-.3,-.4)]
for vx,wz in cmds: print(step,'track',(vx,wz),run(m,[(0,0,0),(2,vx,wz)],12),flush=True)
for vx,wz in cmds[1:]:
    # stops at eight phases of the gait
    r=[run(m,[(0,0,0),(2,vx,wz),(6+h*.1,0,0)],13) for h in range(8)]; bad=[x for x in r if isinstance(x,str)]
    print(step,'stop from',(vx,wz),'%d/8'%(8-len(bad)),bad,'rest vx %+.3f'%np.mean([x[0] for x in r if not isinstance(x,str)] or [9]),flush=True)
for a in ((1,.4),(1,-.4),(-.3,.4),(-.3,-.4)):
    b=(-.3 if a[0]>0 else 1,-a[1]); r=[run(m,[(0,0,0),(2,*a),(6+h*.1,*b)],13) for h in range(8)]
    print(step,'reverse',a,b,'%d/8'%sum(not isinstance(x,str) for x in r),flush=True)
for mu in (.5,.7):
    q=model(mu)
    for vx,wz in ((0,0),(1,0),(-.3,0),(.5,.4)): print(step,'friction',mu,(vx,wz),run(q,[(0,0,0),(2,vx,wz),(8,0,0)],13),flush=True)
print(step,'60 s mixed',run(m,[(0,0,0)]+[(2+5*i,*cmds[(7*i)%15]) for i in range(11)],60),flush=True)
