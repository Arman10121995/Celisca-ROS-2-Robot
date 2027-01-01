"""Deployed policies straight uphill on a tilted plane at several friction values (MuJoCo, holding contacts).

    friction_probe.py POLICY_DIR...      needs install/setup.bash sourced; one core

Speed along the heading in m/s, three headings (-30, 0, 30 deg off uphill); 6 s of walking from a
stand, the last 2.5 s count. MuJoCo takes the larger friction of a pair, so every geom gets the value.
"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'r12-mujoco-foot-creep-2026-12-31'))
import creep_probe as c

FRICTIONS, SPEED = (.4, .5, .6, .75, 1.), .4
for directory in sys.argv[1:]:
    contract = c.PolicyContract.load(directory)
    policy = c.LeggedPolicy(contract, model_path=directory + '/policy.onnx')
    height = c.plant(contract, 0.).stand_height
    print('== %s, command %.1f m/s' % (Path(directory).name, SPEED))
    print('slope ' + ''.join('%20s' % ('friction %.2f' % v) for v in FRICTIONS))
    for slope in (0., 12., 16., 18., 20., 22.):
        env = c.plant(contract, slope); env.stand_height = height
        cells = []
        for friction in FRICTIONS:
            env.model.geom_friction[:, 0] = friction
            rows = [c.run(env, policy, slope, h, ('elliptic', 10., 0), walk_s=6., stand_s=1., speed=SPEED)
                    for h in (-30, 0, 30)]
            cells.append(' '.join('fell' if 'fell' in r else '%.2f' % (r['speed'] * SPEED) for r in rows))
        print('%4.0f  ' % slope + ''.join('%20s' % x for x in cells), flush=True)
