"""Closed loop: the real Hybrid-A* server, a kinematic car and a copy of RPP's carrot and collision rules."""
import sys,math,time,json,argparse,numpy as np,cv2,rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
A=argparse.ArgumentParser();A.add_argument('--start',nargs=3,type=float,default=[-1.72,-1.58,.34]);A.add_argument('--goal',nargs=2,type=float,default=[3.875,-1.175])
A.add_argument('--look',type=float,default=.6);A.add_argument('--backup',type=float,nargs='+',default=[.3]);A.add_argument('--lag',type=float,default=.15);A.add_argument('--yaw',type=float,default=math.pi/2);A.add_argument('--off',nargs=2,type=float,default=[-.09,-.03]);A.add_argument('--out');A.add_argument('--activate',action='store_true');A.add_argument('--foot',nargs=4,type=float,default=[.10,-.42,.17,-.17])
a=A.parse_args()
M='src/robot_lab_maps/maps/nav_warehouse/maps/map.pgm';im=cv2.imread(M,0);R=.05;O=-10.
occ=np.flipud((255-im)/255.>.65)
rclpy.init();n=Node('car_loop')
g=OccupancyGrid();g.header.frame_id='map';g.info.resolution=R;g.info.height,g.info.width=occ.shape;g.info.origin.position.x=g.info.origin.position.y=O;g.info.origin.orientation.w=1.;g.data=(occ*100).astype(np.int8).ravel().tolist()
pub=n.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));pub.publish(g)
tf=TransformBroadcaster(n);x,y,th=a.start
def send():
    t=TransformStamped();t.header.stamp=n.get_clock().now().to_msg();t.header.frame_id='map';t.child_frame_id='base_footprint'
    t.transform.translation.x=x+a.off[0];t.transform.translation.y=y+a.off[1];t.transform.rotation.z=math.sin(th/2);t.transform.rotation.w=math.cos(th/2);tf.sendTransform(t)
n.create_timer(.02,send)
c=ActionClient(n,ComputePathToPose,'compute_path_to_pose')
def spin(f,s=8):
    e=time.time()+s
    while not f.done() and time.time()<e: rclpy.spin_once(n,timeout_sec=.02)
    return f.result() if f.done() else None
def plan():
    e=time.time()+.1
    while time.time()<e: rclpy.spin_once(n,timeout_sec=.01)
    q=ComputePathToPose.Goal();q.goal.header.frame_id='map';q.goal.pose.position.x,q.goal.pose.position.y=a.goal;q.goal.pose.orientation.z=math.sin(a.yaw/2);q.goal.pose.orientation.w=math.cos(a.yaw/2);q.planner_id='GridBased'
    h=spin(c.send_goal_async(q));r=spin(h.get_result_async())
    if r is None or r.status!=4: return None
    return np.array([[p.pose.position.x,p.pose.position.y,2*math.atan2(p.pose.orientation.z,p.pose.orientation.w)] for p in r.result.path.poses])
f,b,l,rr=a.foot;per=[]
for u in np.linspace(b,f,14): per+=[(u,l),(u,rr)]
for v in np.linspace(rr,l,9): per+=[(f,v),(b,v)]
per=np.array(per)
def hit(X,Y,T):
    k,s=math.cos(T),math.sin(T);px=X+k*per[:,0]-s*per[:,1];py=Y+s*per[:,0]+k*per[:,1]
    return occ[((py-O)/R).astype(int),((px-O)/R).astype(int)].any()
if a.activate:
    from lifecycle_msgs.srv import ChangeState
    z=n.create_client(ChangeState,'/planner_server/change_state');z.wait_for_service(30)
    for i in (1,3):
        q=ChangeState.Request();q.transition.id=i;print('transition',i,spin(z.call_async(q),30))
    sys.exit()
if not c.wait_for_server(40): sys.exit('no planner')
plans=[];track=[];log=[];t=0.;P=None;k=0.;fails=0;stop=0;nextp=0.
while t<90:
    if t>=nextp:
        q=plan();nextp=t+1.
        if q is not None: P=q;plans.append((round(t,2),q.round(3).tolist()))
        else: log.append((round(t,2),'noplan'))
        if P is None: break
    ex,ey=x+a.off[0],y+a.off[1]
    if math.dist((ex,ey),a.goal)<.1: log.append((round(t,2),'GOAL'));break
    i=int(np.argmin(np.hypot(P[:,0]-ex,P[:,1]-ey)));Q=P[i:]
    end=len(Q);sg=1
    d=np.diff(Q[:,:2],axis=0)
    for j in range(1,len(d)):
        if d[j]@d[j-1]<0: end=j+1;break
    D=np.hypot(Q[:end,0]-ex,Q[:end,1]-ey);w=np.nonzero(D>=a.look)[0];C=Q[w[0]] if len(w) else Q[end-1]
    dx,dy=C[0]-ex,C[1]-ey;lx=math.cos(th)*dx+math.sin(th)*dy;ly=-math.sin(th)*dx+math.cos(th)*dy
    sg=1 if lx>=0 else -1;L2=lx*lx+ly*ly;kc=2*ly/L2 if L2>.001 else 0.
    v=.4*(min(1,abs(1/kc)/.6) if abs(kc)>1e-6 else 1);v=max(v,.25)*sg
    X,Y,T=x,y,th;bad=False;s_=0
    while s_<min(abs(v),math.sqrt(L2)):
        X+=sg*.05*math.cos(T);Y+=sg*.05*math.sin(T);T+=sg*.05*kc;s_+=.05
        if hit(X,Y,T): bad=True;break
    if bad:
        stop+=1;t+=.05
        if stop>6:
            log.append((round(t,2),'collision ahead',round(x,2),round(y,2),round(th,2)))
            if fails==3: log.append('ABORT');break
            B=a.backup[fails%len(a.backup)];fails+=1;done=0.
            while done<B and not hit(x-.1*math.cos(th),y-.1*math.sin(th),th): x-=.0075*math.cos(th);y-=.0075*math.sin(th);done+=.0075;t+=.05;track.append((x,y,th))
            log.append(('back',round(done,2)));t+=1;stop=0;nextp=t;k=0.
        continue
    stop=0
    kk=max(-2.,min(2.,kc));k+=(kk-k)*min(1,.05/a.lag)
    x+=v*.05*math.cos(th);y+=v*.05*math.sin(th);th+=v*.05*k;t+=.05;track.append((x,y,th))
    if hit(x,y,th): log.append((round(t,2),'CONTACT',round(x,2),round(y,2)));break
print(a.look,a.backup,a.start,a.goal,log)
if a.out: json.dump(dict(plans=plans,track=track,log=log),open(a.out,'w'))
