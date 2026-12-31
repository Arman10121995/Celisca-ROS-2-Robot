"""Leg odometry against truth along the walk: distance lost per second, by slope and command."""
import sys,glob,sqlite3,math,bisect,numpy as np
sys.argv,ar=[sys.argv[0]],sys.argv[1:]
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
exec(open(__file__.replace('slip.py','slopes.py')).read().split('tot=')[0].split('"""',2)[2])
for b in ar:
    c=sqlite3.connect(glob.glob(b+'*.bag/*.db3')[0]);T={k:(i,get_message(t)) for i,k,t in c.execute('select id,name,type from topics')}
    rd=lambda k:[(ts*1e-9,de(x,T[k][1])) for ts,x in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(T[k][0],))]
    yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    g=[(t,m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose.orientation)) for t,m in rd('/odom/ground_truth')]
    o=[(t,f.transform.translation.x,f.transform.translation.y,yaw(f.transform.rotation)) for t,m in rd('/tf') for f in m.transforms if f.header.frame_id.endswith('odom') and 'map' not in f.header.frame_id]
    v=[(t,m.linear.x,m.angular.z) for t,m in rd('/cmd_vel')]
    at=lambda L,t:L[max(0,bisect.bisect_left(L,(t,))-1)]
    body=lambda a,b_:(math.cos(a[3])*(b_[1]-a[1])+math.sin(a[3])*(b_[2]-a[2]),-math.sin(a[3])*(b_[1]-a[1])+math.cos(a[3])*(b_[2]-a[2]))
    print(b.split('/')[-1],'odom msgs',len(o)); env='generated_hills_legged'
    t=g[-1][0]-8
    while t<g[-1][0]-.4:
        a,a2,q,q2=at(g,t),at(g,t+.5),at(o,t),at(o,t+.5);w=[x[1] for x in v if t<=x[0]<t+.5]
        s,gr=slope(env,a[1],a[2]);A,B=body(a,a2),body(q,q2)
        print('%5.1f true %+.3f %+.3f  odom %+.3f %+.3f  cmd %.2f slope %2.0f uphill %+.2f'%(t-g[-1][0],*A,*B,np.mean(w) if w else 0,s,(math.cos(a[3])*gr[0]+math.sin(a[3])*gr[1])))
        t+=.5
