"""The Robotiq bench grasp over block placement, friction and self-collision. usage: variants.py <robotiq_description directory>"""
import itertools, json, sys
from pathlib import Path
from design import p, run
p.connect(p.DIRECT)
folder, passed, total = Path(sys.argv[1]).resolve(), 0, 0
for own, mu, dx, dy in itertools.product((False, True), (1., .5), (-.003, 0., .003), (-.003, 0., .003)):
    try: r = run(folder, shift=(dx, dy, 0.), mu=mu, self_collision=own)
    except AssertionError as e: r = dict(failed=['fault '+str(e)])
    total += 1; passed += not r['failed']
    print(json.dumps(dict(self_collision=own, mu=mu, dx=dx, dy=dy, **r)), flush=True)
print(passed, '/', total)
