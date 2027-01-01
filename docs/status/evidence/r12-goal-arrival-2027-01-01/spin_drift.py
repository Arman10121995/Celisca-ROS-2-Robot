"""Body-frame velocity while the command is a pure turn, per recorded mission."""
import sys,glob,sqlite3,math
import numpy as np
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
allrows={}
for pat in sys.argv[1:]:
  for b in sorted(glob.glob(pat)):
    c=sqlite3.connect(b);T={n:(i,get_message(t)) for i,n,t in c.execute('select id,name,type from topics')}
    if '/odom/ground_truth' not in T or '/cmd_vel' not in T: continue
    rd=lambda n:[(ts*1e-9,de(x,T[n][1])) for ts,x in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(T[n][0],))]
    g=[]
    for t,m in rd('/odom/ground_truth'):
        q=m.pose.pose.orientation;p=m.pose.pose.position
        g.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,t,p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
    g=np.array(g); g[:,4]=np.unwrap(g[:,4])
    v=[(t,m.linear.x,m.linear.y,m.angular.z) for t,m in rd('/cmd_vel')]
    # segments of pure turning of one sign
    segs=[];cur=None
    for t,x,y,w in v:
        pure=abs(x)<1e-3 and abs(y)<1e-3 and abs(w)>.2
        if pure and cur and np.sign(w)==cur[2] and t-cur[1]<.5: cur[1]=t
        else:
            if cur: segs.append(cur)
            cur=[t,t,np.sign(w)] if pure else None
    if cur: segs.append(cur)
    sim='_'.join(b.split('/')[-1].split('_')[3:4]) ; key=b.split('/')[-1].split('_seed')[0].replace('unitree_','').replace('_29dof','')
    for a,e,s in segs:
        i,j=np.searchsorted(g[:,1],[a,e])
        if j-i<5: continue
        G=g[i:j]; dt=G[-1,0]-G[0,0]; dy=G[-1,4]-G[0,4]
        if abs(dy)<.5 or dt<=0: continue
        d=np.diff(G[:,2:4],axis=0); h=(G[1:,4]+G[:-1,4])/2
        bx=(np.cos(h)*d[:,0]+np.sin(h)*d[:,1]).sum(); by=(-np.sin(h)*d[:,0]+np.cos(h)*d[:,1]).sum()
        allrows.setdefault((key,int(s)),[]).append((bx/abs(dy),by/abs(dy),abs(dy)/dt,abs(dy),math.hypot(*(G[-1,2:4]-G[0,2:4]))))
for k,r in sorted(allrows.items()):
    r=np.array(r); w=r[:,3]; m=(r*w[:,None]).sum(0)/w.sum(); sd=r.std(0)
    print('%-34s %+d n=%2d turned %5.1f rad | per rad: fwd %+.3f±%.3f left %+.3f±%.3f m | %.2f rad/s | net %.2f m'%(k[0],k[1],len(r),w.sum(),m[0],sd[0],m[1],sd[1],m[2],r[:,4].mean()))
