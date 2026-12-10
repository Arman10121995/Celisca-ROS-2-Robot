import itertools, json, sys, design, pybullet as p
p.connect(p.DIRECT); out=open(sys.argv[1],'w')
for cx, thr, thf, mass in itertools.product((0.087,0.0885,0.09,0.0915,0.093),(0.86,0.88,0.9,0.92,0.94),(1.0,1.1,1.2),(0.05,0.1,0.15)):
    pose={"joint_1.0":1.0,"joint_2.0":0.4,"joint_3.0":0.4,"joint_5.0":1.0,"joint_6.0":0.4,"joint_7.0":0.4,
          "joint_12.0":thr,"joint_13.0":0.6,"joint_14.0":thf,"joint_15.0":thf}
    try: r=design.run(pose, cube=(cx,0.,0.05), mass=mass)
    except AssertionError as e: r=dict(error=str(e)[:80])
    r.update(cx=cx,thr=thr,thf=thf,mass=mass); out.write(json.dumps(r)+'\n'); out.flush()
