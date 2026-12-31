"""Routes on the hill maps with the present free/blocked costs and with slope-graded costs (Dijkstra, Smac-like step cost)."""
import json,math,sys
import numpy as np, cv2
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
T='/workspace/molar/robot_lab_runtime/terrain/'; RES=.1; N=400
def terrain(m):
    man=json.load(open(T+m+'/manifest.json')); relief=man['inputs']['relief_m']; size=man['inputs']['size_m']
    import glob
    im=cv2.imread(T+m+'/worlds/'+m+'.png',-1).astype(float)[::-1]; z=im/im.max()*relief
    occ=cv2.imread(T+m+'/maps/map.pgm',-1)[::-1]<50
    n=z.shape[0]; d=size/(n-1)
    c=(np.arange(N)+.5)*RES; Y,X=np.meshgrid(c,c,indexing='ij')
    gy,gx=np.gradient(z,d); s=np.degrees(np.arctan(np.hypot(gx,gy)))
    return occ, map_coordinates(s,[Y/d,X/d],order=1,mode='nearest'), map_coordinates(z,[Y/d,X/d],order=1,mode='nearest')
def cost(occ,slope,inscribed,radius,scale,lo=None,hi=None,top=200):
    dist=distance_transform_edt(~occ)*RES
    c=np.where(dist<=inscribed,253,np.where(dist<=radius,252*np.exp(-scale*(dist-inscribed)),0.))
    if lo is not None: c=np.maximum(c,np.clip((slope-lo)/(hi-lo),0,1)*top)
    return c
def graph(c,mult=2.):
    free=c<253; idx=np.arange(N*N).reshape(N,N); R=[];C=[];W=[]
    for dy,dx in((0,1),(1,0),(1,1),(1,-1)):
        a=(slice(0,N-dy),slice(max(0,-dx),N-max(0,dx))); b=(slice(dy,N),slice(max(0,dx),N+min(0,dx)))
        ok=free[a]&free[b]; L=math.hypot(dx,dy)*RES
        for p,q in((a,b),(b,a)): R.append(idx[p][ok]);C.append(idx[q][ok]);W.append(L*(1+mult*c[q][ok]/252))
    return coo_matrix((np.concatenate(W),(np.concatenate(R),np.concatenate(C))),shape=(N*N,N*N)).tocsr()
cell=lambda x,y:(int((y+20)/RES),int((x+20)/RES))
def route(g,c,a,b):
    f=np.argwhere(c<253); near=lambda p:tuple(f[np.hypot(*(f-np.array(cell(*p))).T).argmin()])
    a,b=near(a),near(b); D,P=dijkstra(g,indices=a[0]*N+a[1],return_predecessors=True); k=b[0]*N+b[1]
    if not np.isfinite(D[k]): return None
    o=[k]
    while P[o[-1]]>=0: o.append(P[o[-1]])
    o=np.array(o[::-1]); return np.stack([o//N,o%N],1)
if __name__=='__main__':
    ROB=dict(unitree_a1=(.16,.7,2.),unitree_go2=(.18,.7,2.),unitree_b2=(.25,.9,2.),unitree_g1_29dof=(.3,.6,3.))
    M={m:terrain(m) for m in('generated_hills','generated_hills_legged')}; tot={}
    for l in open('docs/status/evidence/r12-mujoco-foot-creep-2026-12-31/cells.txt'):
        r,m,seed,*g=l.split(); g=list(map(float,g)); occ,sl,z=M[m]; out=[r[8:],m[10:],seed]
        for name,kw in dict(now={},g8=dict(lo=8,hi=25),g5=dict(lo=5,hi=20)).items():
            c=cost(occ,sl,*ROB[r],**kw); G=graph(c); q=[]
            for a,b in(((0,0),g[:2]),(g[:2],g[2:])):
                p=route(G,c,a,b)
                if p is None: q.append((0,99,99)); continue
                s=sl[p[:,0],p[:,1]]; step=np.hypot(*np.diff(p,axis=0).T)*RES; q.append((step.sum(),s.max(),step[s[1:]>15].sum()))
            out.append('%s: %s'%(name,' '.join('%4.1fm %2.0f° %3.1f'%v for v in q))); t=tot.setdefault((m,name),[0,0,[]]); t[0]+=sum(v[0] for v in q); t[1]+=sum(v[2] for v in q); t[2]+=[v[1] for v in q]
        print(' | '.join(out))
    for k,v in tot.items(): print(k,'length %.1f, above 15° %.1f m, mean of steepest %.1f°'%(v[0],v[1],np.mean(v[2])))
