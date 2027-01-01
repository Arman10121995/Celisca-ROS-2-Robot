# How deep the feet press and how fast they come down, 0.4 m/s on level ground, 4 robots for 4 s: landing_speed.py POLICY_DIR...
import sys, numpy as np, mujoco
from pathlib import Path
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract
for d in sys.argv[1:]:
    c=PolicyContract.load(d); env=lt.LeggedTrainingEnv(c.source['profile'],'walk',4,threads=1,seed=1,episode_s=1e9,sticking_contacts=True)
    ps=[LeggedPolicy(c,model_path=d+'/policy.onnx') for _ in range(4)]; env.reset_all(); [p.reset() for p in ps]
    m=env.model; D=mujoco.MjData(m); feet=[[int(g) for g in f[1]] for f in lt._feet(m)]; W=sum(m.body_mass)*9.81
    F=[];dep=[];v=[];tq=[]; prev=None
    for s in range(300):
        q,w=env._split(env.state); env.commands[:]=(.4,0,0)
        for i,p in enumerate(ps): p.step(LeggedState(dict(zip(env.names,q[i,env.qpos_index])),dict(zip(env.names,w[i,env.qvel_index])),q[i,3:7],w[i,3:6]),(.4,0,0))
        env.step(np.array([p.actions for p in ps]))
        if s<100: continue
        q,w=env._split(env.state)
        for i in range(4):
            D.qpos[:],D.qvel[:]=q[i],w[i]; mujoco.mj_forward(m,D); row=[]
            for f in feet:
                g=f[0]; z=D.geom_xpos[g][2]-m.geom_size[g][0]; dep.append(-z) if z<0 else None
                vel=np.zeros(6); mujoco.mj_objectVelocity(m,D,mujoco.mjtObj.mjOBJ_GEOM,g,vel,0); row.append((z,vel[5]))
            v.append(min((b for a,b in row if -.01<a<.01),default=0))
    dep=np.array(dep); v=np.array(v)
    print(Path(d).parent.name if Path(d).name=='policy' else Path(d).name,'weight %.0f N'%W,'depth mm',np.round(np.percentile(dep,(10,50,90))*1e3,1),'foot speed down near the ground m/s 10/1 %%: %s'%np.round(np.percentile(v,(10,1)),2), 'feet down %.2f'%(len(dep)/(800*4)), 'size',[float(m.geom_size[f[0]][0]) for f in feet][:1])
