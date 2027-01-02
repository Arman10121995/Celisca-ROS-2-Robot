"""clearance.py DIR…: least distance from the centre and from the outline of the A1 to an occupied map cell on the way to goal B (the whole run if goal A was not reached), by truth and by estimate."""
import sys,glob,sqlite3,math,json,re,yaml,cv2,os,numpy as np
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
def field(m):
    p='/workspace/molar/robot_lab_runtime/terrain/%s/maps/map.yaml'%m; y=yaml.safe_load(open(p)); im=cv2.imread(os.path.join(os.path.dirname(p),y['image']),0)
    return cv2.distanceTransform(((255-im)/255.<=y['occupied_thresh']).astype(np.uint8),cv2.DIST_L2,5)*y['resolution'],y['origin'],y['resolution']
EDGE=[(x,s*.16) for x in np.linspace(-.3,.3,7) for s in (-1,1)]+[(s*.3,y) for y in (-.08,0,.08) for s in (-1,1)]
def at(F,x,y):
    d,o,r=F; i=d.shape[0]-1-int((y-o[1])/r); k=int((x-o[0])/r); return d[i,k] if 0<=i<d.shape[0] and 0<=k<d.shape[1] else 9.
for d in sys.argv[1:]:
  for b in sorted(glob.glob(d+'/*a1_*hills*.bag/*.db3')):
    j=json.load(open(b.split('.json')[0]+'.json')); G=j['goal_b']; n=b.split('/')[-1].split('.json')[0]; F=field(re.search(r'(generated_hills(_legged)?)_seed',n).group(1))
    c=sqlite3.connect(b); T={n:(i,get_message(t)) for i,n,t in c.execute('select id,name,type from topics')}
    out=[]
    for topic in ('/odom/ground_truth','/terrain_localization/pose'):
      P=[de(x,T[topic][1]).pose.pose for x, in c.execute('select data from messages where topic_id=? order by timestamp',(T[topic][0],))]
      A=j['goal_a']; k=max((i for i,p in enumerate(P) if math.hypot(p.position.x-A['x'],p.position.y-A['y'])<.3),default=0); best=(9,9,0,0)
      for p in P[k:]:
        x,y,q=p.position.x,p.position.y,p.orientation; w=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2)); C,Z=math.cos(w),math.sin(w)
        e=min(at(F,x+C*a-Z*v,y+Z*a+C*v) for a,v in EDGE); best=min(best,(e,at(F,x,y),x,y))
      out.append('%s outline %.2f centre %.2f at (%.2f, %.2f)'%(topic.split('/')[1][:7],*best))
    print('%-50s goal clear %.2f | %s'%(n[11:],at(F,G['x'],G['y']),' | '.join(out)))
