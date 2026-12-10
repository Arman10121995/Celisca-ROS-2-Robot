import json, design, pybullet as p
from pathlib import Path
from robot_lab_utils.allegro_bench import GRASP, bench_description
p.connect(p.DIRECT)
design.desc=bench_description((design.SRC/'allegro_hand_right.urdf').read_text(), design.SRC); Path('bench.urdf').write_text(design.desc)
from robot_lab_utils.allegro_bench import articulation; design.cfg=articulation(design.desc)
for staged in (False, True):
    for dx in (-.006,-.003,0,.003,.006):
        for muh in (.5,1.):
            try: r=design.run(GRASP, cube=(.075+dx,0.,.05), gap=.002, mu_hand=muh, staged=staged)
            except AssertionError as e: r=dict(error=str(e)[:40])
            ok='error' not in r and abs(r['held_rise']-.05)<.01 and max(map(abs,r['held_tilt'][:2]))<.15
            print('S', staged, dx, muh, ok, json.dumps({k:r.get(k) for k in ('grasp_shift','held_rise','held_tilt')}), flush=True)
