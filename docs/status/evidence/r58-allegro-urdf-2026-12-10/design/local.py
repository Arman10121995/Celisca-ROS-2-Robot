import itertools, json, sys, design, pybullet as p
p.connect(p.DIRECT); out=open(sys.argv[1],'w')
for cx, prox, mid, thr, thf, mass in itertools.product((0.085,0.09,0.095),(0.9,1.0,1.1),(0.3,0.4,0.5),(0.8,0.9,1.0),(0.9,1.0,1.1),(0.1,)):
    pose={"joint_1.0":prox,"joint_2.0":mid,"joint_3.0":mid,"joint_5.0":prox,"joint_6.0":mid,"joint_7.0":mid,
          "joint_12.0":thr,"joint_13.0":0.6,"joint_14.0":thf,"joint_15.0":thf}
    try: r=design.run(pose, cube=(cx,0.,0.05), mass=mass)
    except AssertionError as e: r=dict(error=str(e)[:80])
    r.update(cx=cx,prox=prox,mid=mid,thr=thr,thf=thf,mass=mass); out.write(json.dumps(r)+'\n'); out.flush()
