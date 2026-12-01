import json,math,sqlite3,glob,bisect,sys
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
for prefix in sys.argv[1:]:
    db=sqlite3.connect(glob.glob(prefix+'.tf.bag/*.db3')[0])
    topics={i:(n,get_message(t)) for i,n,t in db.execute('select id,name,type from topics')}
    odom=[]
    for tid,data in db.execute('select topic_id,data from messages order by timestamp'):
        n,cls=topics[tid]
        if n!='/tf': continue
        for tf in deserialize_message(data,cls).transforms:
            if tf.header.frame_id=='odom' and tf.child_frame_id=='base_footprint':
                st=tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9; tr=tf.transform
                odom.append((st,(tr.translation.x,tr.translation.y,yaw(tr.rotation))))
    truth=json.load(open(prefix+'.trace.json'))['samples']; ot=[o[0] for o in odom]
    out=[];turned=0;prev=None
    for s in truth:
        i=bisect.bisect_left(ot,s['stamp_s'])
        if i>=len(odom): break
        if prev is not None: turned+=abs(math.remainder(s['yaw']-prev,math.tau))
        prev=s['yaw']
        out.append((s['stamp_s'],math.degrees(math.remainder(odom[i][1][2]-s['yaw'],math.tau)),math.degrees(turned)))
    marks=[o for o in out if o[0]>=10][:1]+[o for o in out if o[0]>=30][:1]+out[-1:]
    print(prefix, ' '.join('t=%.0f yaw-err %.1f deg after %.0f deg turned'%m for m in marks))
