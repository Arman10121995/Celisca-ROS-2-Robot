"""The A1's deployed policy uphill on a tilted plane (MuJoCo, holding contacts): share of the commanded speed.

    uphill_probe.py      needs install/setup.bash sourced; about 2 min on one core

Uses creep_probe.py of the foot-creep round: 6 s of walking from a stand, the last 2.5 s count.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'r12-mujoco-foot-creep-2026-12-31'))
import creep_probe as c
D = 'install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar/a1_legged_gym'
contract = c.PolicyContract.load(D)
height = c.plant(contract, 0.).stand_height
policy = c.LeggedPolicy(contract, model_path=D + '/policy.onnx')
SPEEDS, HEADINGS = (.2, .25, .3, .35, .4, .5), (-30, 0, 30)
print('Speed in m/s at headings %s deg off straight uphill' % (HEADINGS,))
print('slope ' + ''.join('%20s' % ('cmd %.2f' % v) for v in SPEEDS))
for slope in (0., 5., 10., 15., 18., 20., 22., 25.):
    env = c.plant(contract, slope); env.stand_height = height
    cells = []
    for speed in SPEEDS:
        rows = [c.run(env, policy, slope, h, ('elliptic', 10., 0), walk_s=6., stand_s=1., speed=speed) for h in HEADINGS]
        cells.append(' '.join('fell' if 'fell' in r else '%.2f' % (r['speed'] * speed) for r in rows))
    print('%4.0f  ' % slope + ''.join('%20s' % x for x in cells), flush=True)
