import numpy as np, itertools
import tripod
rows=[]
for size, gap, cx, cy in itertools.product((.03,.04), (.01,.02,.03,.045), (.31,.33,.35), (.0,.015,.03)):
    q, err = tripod.design_pose(cx, size, cy=cy, gap=gap, dz_f=0.)
    e = {k: (float(np.linalg.norm(v[:3])), float(np.linalg.norm(v[3:]))) for k, v in err.items()}
    worst = max(v[0] for v in e.values())
    rows.append((worst, size, gap, cx, cy, {k:(round(a,1),round(b,1)) for k,(a,b) in e.items()}, {k: round(float(v), 2) for k, v in q.items()}))
for r in sorted(rows, key=lambda r: r[0])[:12]: print(r)
