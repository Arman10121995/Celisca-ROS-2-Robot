import itertools, json, sys, design, pybullet as p
p.connect(p.DIRECT); out=open(sys.argv[1],'w')
def ok(r): return 'error' not in r and abs(r['held_rise']-.05)<.01 and r['held_support_contacts']==0 and max(map(abs,r['held_tilt'][:2]))<.15 and abs(r['end'][2])<.005 and r['hand_contacts_end']==0
for cx, mid, thr, thf, prox in itertools.product((0.075,0.08,0.085),(0.5,0.6,0.7),(0.8,0.9,1.0),(1.5,1.6),(1.5,1.57)):
    pose={"joint_1.0":prox,"joint_2.0":mid,"joint_3.0":mid,"joint_5.0":prox,"joint_6.0":mid,"joint_7.0":mid,
          "joint_9.0":prox,"joint_10.0":mid,"joint_11.0":mid,"joint_12.0":thr,"joint_13.0":0.6,"joint_14.0":min(thf,1.644),"joint_15.0":thf}
    res=[]
    for dx, muh in ((-.003,1.),(.003,1.),(0.,.5),(0.,1.)):
        try: r=design.run(pose, cube=(cx+dx,0.,0.05), gap=.002, mu_hand=muh)
        except AssertionError as e: r=dict(error=str(e)[:60])
        res.append(r)
    tilt=max((max(map(abs,r['held_tilt'][:2])) for r in res if 'error' not in r), default=9)
    out.write(json.dumps(dict(cx=cx,prox=prox,mid=mid,thr=thr,thf=thf,score=sum(map(ok,res)),max_tilt=round(tilt,3),runs=res))+'\n'); out.flush()
