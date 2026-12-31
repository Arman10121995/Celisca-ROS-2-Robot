import creep_probe as c
R='install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar/'; D=R+'b2_robot_lab'
k=c.PolicyContract.load(D); h=c.plant(k,0.).stand_height; pol=c.LeggedPolicy(k,model_path=D+'/policy.onnx')
E={s:c.plant(k,s) for s in (5.,10.,20.)}
for e in E.values(): e.stand_height=h
for v in (.2,.4,.6,.8,1.):
    for setting in (('pyramidal',1.,0),('elliptic',10.,0)):
        print(v,setting[0],' | '.join('%g: %s'%(s,' '.join(str(c.run(e,pol,s,d,setting,speed=v).get('speed','fell')) for d in (0,180))) for s,e in E.items()),flush=True)
