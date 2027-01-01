"""First moment the trunk tips past 60 deg in each mission bag, and the seconds before it (with -v)."""
import sys,glob,sqlite3,math,bisect,os
from rclpy.serialization import deserialize_message as de
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
v='-v' in sys.argv
for d in [a for a in sys.argv[1:] if a!='-v']:
  for b in sorted(glob.glob(d+'/*.tf.bag/*.db3') or glob.glob(d+'*.tf.bag/*.db3')):
    c=sqlite3.connect(b);T=dict(c.execute('select name,id from topics'))
    if '/odom/ground_truth' not in T: continue
    rd=lambda n,M:[(t*1e-9,de(x,M)) for t,x in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(T[n],))]
    g=rd('/odom/ground_truth',Odometry); tilt=[]
    for t,m in g:
        q=m.pose.pose.orientation; u=1-2*(q.x*q.x+q.y*q.y); tilt.append(math.degrees(math.acos(max(-1,min(1,u)))))
    k=next((i for i,a in enumerate(tilt) if a>60),None)
    n=os.path.basename(os.path.dirname(b))[:-12]
    if k is None: print('%-50s upright, max tilt %.0f'%(n,max(tilt))); continue
    o=g[k][1].pose.pose.position
    print('%-50s FELL at %.1f of %.1f s, x %.2f y %.2f'%(n,g[k][0]-g[0][0],g[-1][0]-g[0][0],o.x,o.y))
    if v:
        w=rd('/cmd_vel',Twist); ts=[a for a,_ in w]; t=g[k][0]-4; tt=[a for a,_ in g]
        while t<g[k][0]+1:
            i=min(len(g)-1,bisect.bisect(tt,t)); m=g[i][1]; q=m.pose.pose.orientation; j=bisect.bisect(ts,t)-1; cm=w[j][1]
            yaw=math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
            roll=math.degrees(math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y)));pit=math.degrees(math.asin(max(-1,min(1,2*(q.w*q.y-q.z*q.x)))))
            tw=m.twist.twist
            print('  %5.1f pos %.2f %.2f %.2f yaw %4.0f roll %4.0f pitch %4.0f v %.2f %.2f wz %.2f | cmd %.2f %.2f'%(t-g[k][0],m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z,yaw,roll,pit,tw.linear.x,tw.linear.y,tw.angular.z,cm.linear.x,cm.angular.z)); t+=.25
