"""Post width for the chosen LEAP grasp (2026-12-17): on Isaac the fingers push the block about 6.7 mm in -y while
closing, which leaves it near the edge of the 12 mm post when set down. Wider posts, with the three-stage release,
over x +-3 mm, y -6..+3 mm and hand friction 0.5/1.0. usage: post.py <out.jsonl>"""
import itertools, json, sys
from multiprocessing import Pool
FINGERS = tuple('joint_%d' % i for i in range(12))
RELEASE = ((FINGERS, 4.), (('joint_14', 'joint_15'), 3.), (('joint_12', 'joint_13'), 4.))


def one(args):
    import design, pybullet as p
    if not p.isConnected(): p.connect(p.DIRECT)
    post, dx, dy, mu_hand = args
    fingers = {}
    for base in (1, 5, 9):
        fingers.update({'joint_%d' % base: 1.85, 'joint_%d' % (base+1): 0., 'joint_%d' % (base+2): 0.})
    thumb = {'joint_12': 1.57, 'joint_14': .25, 'joint_15': 0.}
    try:
        r = design.run(dict(fingers, **thumb), cube=(.063+dx, .02+dy, .04), stages=(thumb, fingers), close_s=(6., 7.),
                       post=post, mu_hand=mu_hand, release=RELEASE)
    except AssertionError as error:
        r = dict(ok=False, error=str(error))
    return dict(args=args, **r)


if __name__ == '__main__':
    grid = list(itertools.product((.012, .016, .02, .024), (-.003, 0., .003), (-.006, -.003, 0., .003), (.5, 1.)))
    with open(sys.argv[1], 'w') as out, Pool(4) as pool:
        for r in pool.imap_unordered(one, grid):
            out.write(json.dumps(r)+'\n'); out.flush()
