"""Slope under the robot over each stored hill mission: slip (measured/commanded speed) by slope, steepest stretch, slope at the end."""
import sys,glob,sqlite3,math,json,bisect,cv2,numpy as np,collections
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
Z={}
def slope(env,x,y,r=.35):
    if env not in Z:
        T='/workspace/molar/robot_lab_runtime/terrain/%s/'%env; m=json.load(open(T+'manifest.json')); q=m['raster']
        im=cv2.imread(T+'worlds/%s.png'%env,-1).astype(float)[::-1]; Z[env]=(im/im.max()*m['inputs']['relief_m'],q['span_m'],q['metres_per_pixel'])
    z,span,d=Z[env]
    def h(px,py):
        u=(px+span/2)/d;v=(py+span/2)/d;i=int(np.clip(u,0,z.shape[1]-2));j=int(np.clip(v,0,z.shape[0]-2));u-=i;v-=j
        return (1-u)*(1-v)*z[j,i]+u*(1-v)*z[j,i+1]+(1-u)*v*z[j+1,i]+u*v*z[j+1,i+1]
    g=((h(x+r/2,y)-h(x-r/2,y))/r,(h(x,y+r/2)-h(x,y-r/2))/r)
    return math.degrees(math.atan(math.hypot(*g))),g
tot=collections.defaultdict(lambda:[0,0.,0.])
for d in sys.argv[1:]:
  for b in sorted(glob.glob(d+'/*hills*.bag/*.db3')):
    n=b.split('/')[-1].split('.json')[0]; env='generated_hills_legged' if 'hills_legged' in n else 'generated_hills'
    try: j=json.load(open(b.split('.json')[0]+'.json'))
    except Exception: continue
    c=sqlite3.connect(b);T={k:(i,get_message(t)) for i,k,t in c.execute('select id,name,type from topics')}
    if '/odom/ground_truth' not in T or '/cmd_vel' not in T: continue
    rd=lambda k:[(ts*1e-9,de(x,T[k][1])) for ts,x in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(T[k][0],))]
    g=[(t,m.pose.pose.position.x,m.pose.pose.position.y) for t,m in rd('/odom/ground_truth')]; v=[(t,m.linear.x) for t,m in rd('/cmd_vel')]
    vt=[q[0] for q in v]; k=0; P=[]; last=None
    for q in g:
        if last is None or q[0]-last>=1.: P.append(q); last=q[0]
    worst=0
    rb=n.split('_')[1]+' '+[s for s in ('gazebo','mujoco','isaac','pybullet') if s in n][0]
    for p,q in zip(P,P[1:]):
        w=[a for t,a in v[bisect.bisect(vt,p[0]):bisect.bisect(vt,q[0])]]
        s,gr=slope(env,(p[1]+q[1])/2,(p[2]+q[2])/2); worst=max(worst,s)
        if w and np.mean(w)>.15:
            dt=q[0]-p[0]; kk=(rb,int(s//5)*5); tot[kk][0]+=1; tot[kk][1]+=math.hypot(q[1]-p[1],q[2]-p[2])/dt; tot[kk][2]+=np.mean(w)
    st=j['steps']; f=next((k_ for k_ in st if isinstance(st[k_],dict) and st[k_].get('passed') is False),None)
    s,gr=slope(env,g[-1][1],g[-1][2]); print(n.replace('generated_','')[8:].ljust(40),'ok  ' if j['passed'] else 'FAIL',(f or '').ljust(16),(st.get(f) or {}).get('outcome','')[:8].ljust(8),'end slope %2.0f'%s,'steepest %2.0f'%worst)
print()
for (rb,s),(n,a,b_) in sorted(tot.items()): print(rb.ljust(16),'%2d-%2d deg'%(s,s+5),'n %4d'%n,'speed/command %.2f'%(a/b_))
