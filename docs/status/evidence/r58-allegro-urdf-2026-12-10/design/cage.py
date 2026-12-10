import itertools, json, sys, design, pybullet as p
p.connect(p.DIRECT); out=open(sys.argv[1],'w')
def ok(r): return 'error' not in r and abs(r['held_rise']-.05)<.01 and r['held_support_contacts']==0 and max(map(abs,r['held_tilt'][:2]))<.15 and abs(r['end'][2])<.005 and r['hand_contacts_end']==0
for cx, prox, mid, thr, thf in itertools.product((0.08,0.09,0.10),(1.2,1.4,1.57),(0.6,0.9,1.2),(0.6,0.9,1.2),(0.8,1.2,1.6)):
    pose={"joint_1.0":prox,"joint_2.0":mid,"joint_3.0":mid,"joint_5.0":prox,"joint_6.0":mid,"joint_7.0":mid,
          "joint_9.0":prox,"joint_10.0":mid,"joint_11.0":mid,"joint_12.0":thr,"joint_13.0":0.6,"joint_14.0":thf,"joint_15.0":thf}
    res=[]
    for dx, muh in ((-.003,1.),(.003,1.),(0.,.5),(0.,1.)):
        try: r=design.run(pose, cube=(cx+dx,0.,0.05), gap=.002, mu_hand=muh)
        except AssertionError as e: r=dict(error=str(e)[:60])
        res.append(r)
    out.write(json.dumps(dict(cx=cx,prox=prox,mid=mid,thr=thr,thf=thf,score=sum(map(ok,res)),runs=res))+'\n'); out.flush()
