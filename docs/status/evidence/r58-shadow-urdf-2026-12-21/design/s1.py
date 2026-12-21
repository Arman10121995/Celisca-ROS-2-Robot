"""Search 1: thumb opposition then three fingers fold; block placement and sizes."""
import itertools, json, sys
import pybullet as p
import design
p.connect(p.DIRECT)
FING=('FF','MF','RF')
out=open(sys.argv[1],'a')
for size, cx, th5, th4, j3, j2 in itertools.product((.04,), (.30,.32,.34), (.6,1.0), (.8,1.2), (1.2,1.5), (0.,.5)):
    thumb={'THJ5':th5,'THJ4':th4}
    fingers={'%sJ3'%f:j3 for f in FING}; fingers.update({'%sJ2'%f:j2 for f in FING}); fingers.update({'%sJ1'%f:j2 for f in FING})
    rel=[[list(fingers),5.],[list(thumb),5.]]
    kw=dict(module='shadow_bench',cube=[cx,.02,size],post=.012,close_s=[6,7],stages=[thumb,fingers],release=rel)
    try: res=design.run({},**kw)
    except Exception as e: res=dict(error=str(e))
    res['kw']=dict(size=size,cx=cx,th5=th5,th4=th4,j3=j3,j2=j2)
    out.write(json.dumps(res)+'\n'); out.flush()
