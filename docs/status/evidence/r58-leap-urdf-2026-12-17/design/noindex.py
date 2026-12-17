"""Without the index finger in the grasp (2026-12-17): on Isaac the index finger slips past the block's +y edge and
presses the thumb (joint_13 to its limit, one articulation fault in three). The index held straight or only partly
closed, the middle and ring at 1.85, block y 0.01-0.02, over x/y +-3 mm and friction 0.5/1.0, with self-collision.
usage: noindex.py <out.jsonl>"""
import itertools, json, sys
from multiprocessing import Pool
FINGERS = tuple('joint_%d' % i for i in range(12))
RELEASE = ((FINGERS, 4., ('joint_14', 'joint_15')), (('joint_14', 'joint_15'), 3.), (('joint_12', 'joint_13'), 4.))


def one(args):
    import design, pybullet as p
    if not p.isConnected(): p.connect(p.DIRECT)
    index, cy, dx, dy, mu_hand = args
    fingers = {}
    for base in (1, 5, 9):
        fingers.update({'joint_%d' % base: index if base == 1 else 1.85, 'joint_%d' % (base+1): 0., 'joint_%d' % (base+2): 0.})
    thumb = {'joint_12': 1.57, 'joint_14': .25, 'joint_15': 0.}
    try:
        r = design.run(dict(fingers, **thumb), cube=(.063+dx, cy+dy, .04), stages=(thumb, fingers), close_s=(6., 7.),
                       post=.012, mu_hand=mu_hand, release=RELEASE, self_collision=True)
    except AssertionError as error:
        r = dict(ok=False, error=str(error))
    return dict(args=args, **r)


if __name__ == '__main__':
    grid = list(itertools.product((0., 1.3, 1.5), (.01, .015, .02), (-.003, 0., .003), (-.003, 0., .003), (.5, 1.)))
    with open(sys.argv[1], 'w') as out, Pool(4) as pool:
        for r in pool.imap_unordered(one, grid):
            out.write(json.dumps(r)+'\n'); out.flush()
