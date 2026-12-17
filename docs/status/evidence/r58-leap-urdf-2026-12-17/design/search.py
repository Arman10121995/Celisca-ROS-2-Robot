"""Coarse LEAP grasp search at the nominal placement: a 40 mm, 100 g block between the thumb and the three fingers.
usage: search.py <out.jsonl>"""
import itertools, json, sys
from multiprocessing import Pool


def one(args):
    import design, pybullet as p
    if not p.isConnected(): p.connect(p.DIRECT)
    cx, cy, gap, m, d, th, tf, order = args
    fingers = {}
    for base in (1, 5, 9):
        fingers.update({'joint_%d' % base: m, 'joint_%d' % (base+1): d, 'joint_%d' % (base+2): d})
    thumb = {'joint_12': th, 'joint_14': tf, 'joint_15': tf}
    stages = (fingers, thumb) if order == 'fingers' else (thumb, fingers)
    try:
        r = design.run(dict(fingers, **thumb), cube=(cx, cy, .04), gap=gap, stages=stages, close_s=(7., 6.))
    except AssertionError as error:
        r = dict(ok=False, error=str(error))
    return dict(args=args, **r)


if __name__ == '__main__':
    # 2026-12-17: the first grid (5 s and 4 s stages, as the Allegro) never squeezed: at 0.35 rad/s the fingers reach the
    # block only after about 5 s. Stages are now 7 s and 6 s.
    grid = list(itertools.product((.06, .063, .066), (.015, .02), (.002,), (1.7, 1.85, 2.), (0., .3, .6),
                                  (1.57,), (.2, .45, .7), ('fingers', 'thumb')))
    with open(sys.argv[1], 'w') as out, Pool(4) as pool:
        for r in pool.imap_unordered(one, grid):
            out.write(json.dumps(r)+'\n'); out.flush()
