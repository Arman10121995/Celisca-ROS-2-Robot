"""Commanded against real speed and turn rate (simulation time), by turn command, from mission bags."""
import bisect,glob,math,sqlite3,sys
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message as de
for d in sys.argv[1:]:
  for sim in ('isaac','mujoco','pybullet'):
    rows=[]
    for b in sorted(glob.glob(d+'/*%s*.tf.bag/*.db3'%sim)):
        c=sqlite3.connect(b);T=dict(c.execute('select name,id from topics'))
        rd=lambda n,M:[(t*1e-9,de(x,M)) for t,x in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(T[n],))]
        g=rd('/odom/ground_truth',Odometry); w=rd('/cmd_vel',Twist); tw=[a for a,_ in w]
        st=[m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for _,m in g]
        y=[];o=0
        for _,m in g:
            q=m.pose.pose.orientation;a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))
            if y: a+=2*math.pi*round((y[-1]-a)/(2*math.pi))
            y.append(a)
        i=0
        while i<len(g):
            j=bisect.bisect(st,st[i]+1.)
            if j>=len(g): break
            lo,hi=bisect.bisect(tw,g[i][0]-.3),bisect.bisect(tw,g[j][0])
            cs=[w[k][1] for k in range(lo,hi)]
            if len(cs)>4 and min(x.linear.x for x in cs)>.3:
                wz=sum(x.angular.z for x in cs)/len(cs)
                if max(x.angular.z for x in cs)-min(x.angular.z for x in cs)<.4:
                    p,r=g[i][1].pose.pose.position,g[j][1].pose.pose.position;dt=st[j]-st[i]
                    rows.append((abs(wz),math.copysign(1,wz)*(y[j]-y[i])/dt,math.hypot(r.x-p.x,r.y-p.y)/dt))
            i=j
    print(d.split('/')[-1],sim,len(rows))
    for a,b in ((0,.2),(.2,.5),(.5,.8),(.8,1.1),(1.1,1.6),(1.6,2.5)):
        s=[r for r in rows if a<=r[0]<b]
        if s: 
            med=lambda k:sorted(r[k] for r in s)[len(s)//2]
            print('   cmd turn %.1f-%.1f  n %3d  cmd %.2f real %.2f  speed %.2f  radius %.2f'%(a,b,len(s),med(0),med(1),med(2),med(2)/max(.01,abs(med(1)))))
