import itertools, json, sys, design, pybullet as p
p.connect(p.DIRECT)
best=[]
out=open(sys.argv[1],'w')
for cx, size, prox, mid, thr, thf in itertools.product((0.05,0.07,0.09),(0.04,0.05),(1.0,1.3,1.6),(0.4,0.8),(0.9,1.2,1.396),(0.6,1.0)):
    pose={"joint_1.0":prox,"joint_2.0":mid,"joint_3.0":mid,"joint_5.0":prox,"joint_6.0":mid,"joint_7.0":mid,
          "joint_12.0":thr,"joint_13.0":0.6,"joint_14.0":thf,"joint_15.0":thf}
    try: r=design.run(pose, cube=(cx,0.,size))
    except AssertionError as e: r=dict(error=str(e)[:80])
    r.update(cx=cx,size=size,prox=prox,mid=mid,thr=thr,thf=thf)
    out.write(json.dumps(r)+'\n'); out.flush()
