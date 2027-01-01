import sys,bisect,math
import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
for bag in sys.argv[1:]:
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag,storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/cmd_vel','/odom/ground_truth']))
    cmds=[];od=[]
    while r.has_next():
        t,d,w=r.read_next()
        if t=='/cmd_vel': m=deserialize_message(d,Twist); cmds.append((w*1e-9,m.linear.x,m.angular.z))
        else:
            m=deserialize_message(d,Odometry); q=m.pose.pose.orientation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))
            od.append((w*1e-9,m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.pose.position.x,m.pose.pose.position.y,yaw))
    wall=[o[0] for o in od]; bins={}
    # one-second windows with a steady command
    i=0
    for k in range(0,len(od)-60,50):
        a,b=od[k],od[k+50]
        c=[x for x in cmds if a[0]-.1<=x[0]<=b[0]]
        if len(c)<5: continue
        vx=[x[1] for x in c]; wz=[x[2] for x in c]
        if max(vx)-min(vx)>.08: continue
        dt=b[1]-a[1]; f=((b[2]-a[2])*math.cos(a[4])+(b[3]-a[3])*math.sin(a[4]))/dt
        key=(round(sum(vx)/len(vx),1), 'turn' if abs(sum(wz)/len(wz))>.3 else 'straight')
        bins.setdefault(key,[]).append(f)
    print(bag.split('/')[-1][:60]); print('   ',{k:(round(sum(v)/len(v),2),len(v)) for k,v in sorted(bins.items())})
