import json, design, pybullet as p
p.connect(p.DIRECT)
pose={"joint_1.0":1.57,"joint_2.0":.55,"joint_3.0":.55,"joint_5.0":1.57,"joint_6.0":.55,"joint_7.0":.55,"joint_9.0":1.57,"joint_10.0":.55,"joint_11.0":.55,
      "joint_12.0":.85,"joint_13.0":.6,"joint_14.0":1.55,"joint_15.0":1.55}
for dx in (-.006,-.003,0,.003,.006):
    for muh in (.5,1.):
        for gap,mass in ((.002,.1),(.004,.1),(.002,.15)):
            try: r=design.run(pose, cube=(.08+dx,0.,.05), gap=gap, mu_hand=muh, mass=mass)
            except AssertionError as e: r=dict(error=str(e)[:50])
            print('V', dx, muh, gap, mass, json.dumps({k:r.get(k) for k in ('held_rise','held_tilt','end','hand_contacts_end','error')}), flush=True)
