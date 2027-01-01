"""How a robot follows forward commands on the hills: 2 s windows of simulated time, by command and slope along the heading.

    following.py 'GLOB of *.db3'...   then the uphill windows above 12 deg per recording and place (0.5 m)
"""
import sys,glob,sqlite3,math,bisect,collections,re
import numpy as np
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
F='/workspace/molar/ros_ws/bumperbot_ws/docs/status/evidence/r12-mujoco-foot-creep-2026-12-31/slip.py'
src=open(F).read(); i=src.index('for b in ar:'); sv=sys.argv; sys.argv=[F]; __file__=F; exec(src[:i]); sys.argv=sv
bins=collections.defaultdict(list); steep=collections.defaultdict(list)
for pat in sys.argv[1:]:
  for f in sorted(glob.glob(pat)):
    n=f.split('/')[-1]; env='generated_hills_legged' if 'hills_legged' in n else 'generated_hills'
    c=sqlite3.connect(f);T={k:(a,get_message(t)) for a,k,t in c.execute('select id,name,type from topics')}
    if '/cmd_vel' not in T or '/odom/ground_truth' not in T: continue
    rd=lambda k:[(ts*1e-9,de(x,T[k][1])) for ts,x in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(T[k][0],))]
    g=[(t,m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.pose.position,m.pose.pose.orientation) for t,m in rd('/odom/ground_truth')]
    v=[(t,m.linear.x,m.angular.z) for t,m in rd('/cmd_vel')]; tg=[q[0] for q in g]; tv=[q[0] for q in v]
    W=2.0*(tg[-1]-tg[0])/max(1e-3,g[-1][1]-g[0][1]); t=tv[0]+1   # 2 s of simulated time
    while t<tv[-1]-W-1:
        a=bisect.bisect(tv,t);b=bisect.bisect(tv,t+W); w=v[a:b]; t+=W
        if len(w)<5: continue
        vx=np.mean([q[1] for q in w]); wz=np.mean([q[2] for q in w])
        if min(q[1] for q in w)<0.05: continue
        p,q=g[bisect.bisect(tg,w[0][0])%len(g)],g[min(bisect.bisect(tg,w[-1][0]),len(g)-1)]; dt=q[1]-p[1]
        if dt<0.5: continue
        o=p[3]; y=math.atan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y*o.y+o.z*o.z))
        s=((q[2].x-p[2].x)*math.cos(y)+(q[2].y-p[2].y)*math.sin(y))/dt
        sl,gr=slope(env,p[2].x,p[2].y); up=math.degrees(math.atan(gr[0]*math.cos(y)+gr[1]*math.sin(y)))
        m=re.match(r'unitree_(\w+?)_(isaac|mujoco|gazebo|pybullet)_',n); bins[(m[1],m[2],round(vx*10)/10,int(up//5)*5)].append((s,p[2].x,p[2].y,abs(wz)))
        if up>=12: steep[('/'.join(f.split('/')[-4:-2]),n.split('.')[0] or f.split('/')[-2].split('.')[0],round(vx*10)/10,round(p[2].x*2)/2,round(p[2].y*2)/2)].append((s,up))
for k,x in sorted(bins.items()):
    if len(x)>=5: s=[q[0] for q in x]; print('%s %s cmd %.1f slope along heading %3d..%3d n %4d true speed median %.2f p10 %.2f still %3d%%'%(*k,k[3]+5,len(x),np.median(s),np.percentile(s,10),100*np.mean(np.array(s)<0.05)))
print()
for k,x in sorted(steep.items()): print('%-16s %-48s cmd %.1f at (%.1f, %.1f) n %3d true speed median %.2f slope %2.0f'%(*k,len(x),np.median([q[0] for q in x]),np.median([q[1] for q in x])))
