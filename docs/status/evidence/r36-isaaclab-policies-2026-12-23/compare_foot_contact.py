import sys,mujoco,numpy as np,yaml
sys.path.insert(0,'src/robot_lab_mujoco/python')
from robot_lab_mujoco.isaaclab_policy import NativeIsaacLabPolicy as C
prof=yaml.safe_load(open('/workspace/molar/robot_lab_runtime/external_assets/installed/robots.yaml'))['robots']
CMD=dict(stand=(0,0,0),slow=(.12,0,0),q=(.25,0,0),half=(.5,0,0),one=(1,0,0),left=(0,.2,0),right=(0,-.2,0),tl=(0,0,.4),tr=(0,0,-.4))
for r in sys.argv[1:]:
  pr=prof['policy_isaaclab_'+r]
  for var in ('source','nodamp','rigid','rigid+nodamp'):
    print('==',r,var,flush=True)
    for n,cmd in CMD.items():
        s=mujoco.MjSpec.from_file(pr['native_mjcf'])
        s.worldbody.add_geom(name='floor',type=mujoco.mjtGeom.mjGEOM_PLANE,size=[0,0,.05])
        m=s.compile();d=mujoco.MjData(m);c=C(m,d,pr['locomotion_policy_config'],pr['native_mjcf'])
        if 'nodamp' in var: m.dof_damping[c.dof]=0;m.dof_frictionloss[c.dof]=0
        feet=[g for g in range(m.ngeom) if m.geom_type[g]==2 and m.geom_contype[g]]
        if 'rigid' in var: m.geom_solimp[feet]=[.9,.95,.001,.5,2]
        fl=m.geom('floor').id
        d.qpos[c.qpos]=c.nominal;mujoco.mj_forward(m,d)
        V=[];H=[];lift=np.zeros(m.nbody);shin=0;N=0;pen=0;fall=0
        for i in range(round(10/m.opt.timestep)):
            if i%10==0:c.receive(*(cmd if d.time>2 else (0,0,0)))
            c.before_step();mujoco.mj_step(m,d);c.after_step()
            if c.fault: fall=1;break
            if d.time>4:
                N+=1;R=np.zeros(9);mujoco.mju_quat2Mat(R,d.qpos[3:7]);y=np.arctan2(R[3],R[0]);v=d.qvel[:2]
                V.append([np.cos(y)*v[0]+np.sin(y)*v[1],-np.sin(y)*v[0]+np.cos(y)*v[1],d.qvel[5]]);H.append(d.qpos[2])
                t=set();k=0
                for q in range(d.ncon):
                    x=d.contact[q].geom
                    if fl in x:
                        g=x[0] if x[1]==fl else x[1]
                        if g in feet:t.add(g);pen=min(pen,d.contact[q].dist)
                        else:k=1
                shin+=k;lift[0]+=len(t)
        print('%-6s'%n,'FALL' if fall else np.mean(V,0).round(3),'h %.3f feet-down %.2f/4 other-contact %.0f%% pen %.1fmm'%(np.mean(H) if H else 0,lift[0]/max(N,1),100*shin/max(N,1),1000*pen),flush=True)
