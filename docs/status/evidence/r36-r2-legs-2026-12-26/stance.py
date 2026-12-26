"""Can Robonaut 2 stand on two legs, and on one, under its URDF's own joint limits and torques?"""

# python3 stance.py <r2c_sim_full_dynamics URDF> <number of random starts>. The ground force is vertical at the
# centre of the flat end of each foot; collision shapes and link inertia do not matter to a static stance.
import sys, numpy as np, mujoco, xml.etree.ElementTree as ET
from scipy.optimize import least_squares
r=ET.parse(sys.argv[1]).getroot()
for l in r.findall('link'):
    for t in ('visual','collision'):
        for e in l.findall(t): l.remove(e)
c=ET.SubElement(ET.SubElement(r,'mujoco'),'compiler'); c.set('fusestatic','false'); c.set('balanceinertia','true'); c.set('boundmass','1e-4'); c.set('boundinertia','1e-7')
for m in r.findall('material'): r.remove(m)
spec=mujoco.MjSpec.from_string(ET.tostring(r).decode())
root=spec.worldbody.first_body(); root.add_freejoint(); 
m=spec.compile(); d=mujoco.MjData(m)
print('mass',round(sum(m.body_mass),1),'nq',m.nq,'nv',m.nv, 'root',root.name)
J={s:[m.joint('r2/%s_leg/joint%d'%(s,i)).id for i in range(7)] for s in('left','right')}
Q={s:m.jnt_qposadr[J[s]] for s in J}; V={s:m.jnt_dofadr[J[s]] for s in J}
F={s:m.body('r2/%s_leg_foot'%s).id for s in J}
lo=np.concatenate([m.jnt_range[J[s],0] for s in ('left','right')]); hi=np.concatenate([m.jnt_range[J[s],1] for s in ('left','right')])
tors=m.body('r2/waist_center').id
END=.066
g=9.81; W=sum(m.body_mass)*g
def setx(x):
    d.qpos[:]=m.qpos0; d.qpos[:3]=[0,0,x[0]]
    rp=x[1:4]; q=np.zeros(4); mujoco.mju_euler2Quat(q,rp,'xyz'); d.qpos[3:7]=q
    d.qpos[Q['left']]=x[4:11]; d.qpos[Q['right']]=x[11:18]; mujoco.mj_forward(m,d)
def foot(s):
    R=d.xmat[F[s]].reshape(3,3); return d.xpos[F[s]]+R@[0,0,END], R[:,2]
def up(): return -d.xmat[tors].reshape(3,3)[:,2]   # torso frame is z down
def tau(split):
    """leg torques with the weight shared as {side: share} at the soles, ground force vertical through each sole centre"""
    out={}
    bias=d.qfrc_bias.copy()
    for s,k in split.items():
        jp=np.zeros((3,m.nv)); jr=np.zeros((3,m.nv)); p,_=foot(s)
        mujoco.mj_jac(m,d,jp,jr,p,F[s]); bias-=jp.T@np.array([0,0,W*k])
    return bias
def solve(kind,x0,wtau=.3,height=None):
    def f(x):
        setx(x); L,zl=foot('left'); R,zr=foot('right'); com=d.subtree_com[1]; e=[]
        e+=list(3*(zl-[0,0,-1])); e+=list(3*(zr-[0,0,-1])); e+=[10*L[2]]
        if kind=='double':
            e+=[10*R[2]]; mid=(L+R)/2; e+=list(10*(com-mid)[:2]); sp={'left':.5,'right':.5}
        else:
            e+=[10*(R[2]-.05)]; e+=list(10*(com-L)[:2]); sp={'left':1.}
        sep=np.hypot(*(L-R)[:2]); e+=[10*max(0,.20-sep)]
        e+=list(1.0*(up()-[0,0,1]))
        t=tau(sp); leg=np.concatenate([t[V['left']],t[V['right']]])/330.
        e+=list(wtau*np.maximum(0,np.abs(leg)-.8)*5)
        e+=list(.02*leg)
        return np.array(e)
    b=(np.r_[.2,-3.2,-3.2,-3.2,lo],np.r_[2.,3.2,3.2,3.2,hi]); x0=np.clip(x0,b[0]+1e-3,b[1]-1e-3)
    s=least_squares(f,x0,bounds=b,max_nfev=150); setx(s.x); L,zl=foot('left'); R,zr=foot('right'); com=d.subtree_com[1]
    sp={'left':.5,'right':.5} if kind=='double' else {'left':1.}
    t=tau(sp); leg=np.concatenate([t[V['left']],t[V['right']]])
    ref=(L+R)/2 if kind=='double' else L
    return dict(cost=s.cost,x=s.x,off=np.hypot(*(com-ref)[:2]),tilt=np.degrees(np.arccos(np.clip(up()[2],-1,1))),flat=np.degrees(np.arccos(np.clip([-zl[2],-zr[2]],-1,1))),
       lz=L[2],rz=R[2],sep=np.hypot(*(L-R)[:2]),tau=leg,comz=com[2])
rng=np.random.default_rng(0)
setx(np.r_[1.,0,0,0,np.zeros(14)]); print('zero pose torso up',up().round(2),'pelvis z',d.xpos[m.body('r2/pelvis').id].round(2),'feet',foot('left')[0].round(2),foot('right')[0].round(2))
for kind in ('double','single'):
    res=[]
    for k in range(int(sys.argv[2])):
        x0=np.r_[rng.uniform(.6,1.4),[np.pi,0,0]+rng.normal(0,.2,3) if up()[2] else 0,rng.uniform(np.maximum(lo,-1.6),np.minimum(hi,1.6))]
        if k%2: x0[1:4]=rng.normal(0,.2,3)
        res.append(solve(kind,x0))
    ok=[r for r in res if r['off']<.02 and r['tilt']<20 and max(r['flat'])<5 and abs(r['lz'])<.01 and r['sep']>.18]
    print(kind,'feasible',len(ok),'of',len(res),'best cost',min(r['cost'] for r in res))
    for r in sorted(ok,key=lambda r:np.abs(r['tau']).max())[:3]:
        print('  max torque %.0f'%np.abs(r['tau']).max(),'off %.3f tilt %.1f flat %s sep %.2f comz %.2f'%(r['off'],r['tilt'],r['flat'].round(1),r['sep'],r['comz']),'L',r['tau'][:7].round(),'q',r['x'][4:].round(2))
    if not ok:
        for r in sorted(res,key=lambda r:r['cost'])[:3]: print('  near',{k:(np.round(v,2).tolist() if hasattr(v,'__len__') else round(float(v),3)) for k,v in r.items()})
