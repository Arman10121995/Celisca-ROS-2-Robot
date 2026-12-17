"""Release order for the best search-3 grasp (MCP 1.85, thumb 0.25; 2026-12-17): it held in all 18 robustness variants
but opening every joint at once knocked the block off its 12 mm post when it sat 3 mm toward the fingers.
usage: release.py <out.jsonl> [order,order]"""
import itertools, json, sys
from multiprocessing import Pool
FINGERS = tuple('joint_%d' % i for i in range(12)); THUMB = ('joint_12', 'joint_13', 'joint_14', 'joint_15')
ORDERS = dict(together=(((*FINGERS, *THUMB), 6.),), thumb_first=((THUMB, 4.), (FINGERS, 4.)), fingers_first=((FINGERS, 4.), (THUMB, 4.)),
              # 2026-12-17, after Isaac: relax the thumb flexion before swinging it out (the swing dragged the block +y)
              fingers_flex_swing=((FINGERS, 4.), (('joint_14', 'joint_15'), 3.), (('joint_12', 'joint_13'), 4.)),
              # 2026-12-17, after the Isaac round: the still-squeezing thumb flexion pushed the released block 5 mm
              fingers_with_flex=(((*FINGERS, 'joint_14', 'joint_15'), 4.), (('joint_12', 'joint_13'), 4.)),
              # freeze the thumb flexion at its measured angle while the fingers open, then open the thumb
              fingers_hold_flex=((FINGERS, 4., ('joint_14', 'joint_15')), (('joint_14', 'joint_15'), 3.), (('joint_12', 'joint_13'), 4.)))


def one(args):
    import design, pybullet as p
    if not p.isConnected(): p.connect(p.DIRECT)
    order, m, t14, dx, dy, mu_hand = args
    fingers = {}
    for base in (1, 5, 9):
        fingers.update({'joint_%d' % base: m, 'joint_%d' % (base+1): 0., 'joint_%d' % (base+2): 0.})
    thumb = {'joint_12': 1.57, 'joint_14': t14, 'joint_15': 0.}
    try:
        r = design.run(dict(fingers, **thumb), cube=(.063+dx, .02+dy, .04), stages=(thumb, fingers), close_s=(6., 7.),
                       post=.012, mu_hand=mu_hand, release=ORDERS[order])
    except AssertionError as error:
        r = dict(ok=False, error=str(error))
    return dict(args=args, **r)


if __name__ == '__main__':
    orders = sys.argv[2].split(',') if len(sys.argv) > 2 else ['thumb_first', 'fingers_first']
    grid = list(itertools.product(orders, (1.85,), (.25,), (-.003, 0., .003), (-.003, 0., .003), (.5, 1.)))
    with open(sys.argv[1], 'w') as out, Pool(4) as pool:
        for r in pool.imap_unordered(one, grid):
            out.write(json.dumps(r)+'\n'); out.flush()
