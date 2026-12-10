import json, design, pybullet as p, itertools
from pathlib import Path
from robot_lab_utils.allegro_bench import GRASP, bench_description, articulation
p.connect(p.DIRECT)
design.desc=bench_description((design.SRC/'allegro_hand_right.urdf').read_text(), design.SRC); Path('bench.urdf').write_text(design.desc); design.cfg=articulation(design.desc)
for thr, thf, mid in itertools.product((0.8,0.9,1.0),(1.2,1.35,1.5),(0.6,0.8)):
    pose=dict(GRASP, joint_12_0=thr, joint_14_0=thf, joint_15_0=thf, joint_2_0=mid, joint_3_0=mid, joint_6_0=mid, joint_7_0=mid, joint_10_0=mid, joint_11_0=mid)
    n=0; tilts=[]
    for dx in (-.006,-.003,0,.003,.006):
        for muh in (.5,1.):
            try: r=design.run(pose, cube=(.075+dx,0.,.05), gap=.002, mu_hand=muh, staged=True)
            except AssertionError: continue
            ok=abs(r['held_rise']-.05)<.01 and max(map(abs,r['held_tilt'][:2]))<.15 and abs(r['end'][2])<.005
            n+=ok; tilts.append(round(max(map(abs,r['held_tilt'][:2])),3))
    print('P', thr, thf, mid, n, tilts, flush=True)
