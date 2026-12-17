"""LEAP grasp search 3 (2026-12-17): search 2 lifted the block but never set it down, because the curled thumb tip sat
under the block over the 30 mm post. Narrower posts and separate thumb flexions; thumb closes first.
usage: search3.py <out.jsonl>"""
import itertools, json, sys
from multiprocessing import Pool


def one(args):
    import design, pybullet as p
    if not p.isConnected(): p.connect(p.DIRECT)
    cx, post, m, t14, t15 = args
    fingers = {}
    for base in (1, 5, 9):
        fingers.update({'joint_%d' % base: m, 'joint_%d' % (base+1): 0., 'joint_%d' % (base+2): 0.})
    thumb = {'joint_12': 1.57, 'joint_14': t14, 'joint_15': t15}
    try:
        r = design.run(dict(fingers, **thumb), cube=(cx, .02, .04), stages=(thumb, fingers), close_s=(6., 7.), post=post)
    except AssertionError as error:
        r = dict(ok=False, error=str(error))
    return dict(args=args, **r)


if __name__ == '__main__':
    grid = list(itertools.product((.06, .063), (.012, .016, .02, .03), (1.7, 1.85), (.3, .45, .6), (0., .2, .45)))
    with open(sys.argv[1], 'w') as out, Pool(4) as pool:
        for r in pool.imap_unordered(one, grid):
            out.write(json.dumps(r)+'\n'); out.flush()
