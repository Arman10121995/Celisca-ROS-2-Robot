import time, numpy as np, mujoco
def model(n):
    # an n x n grid of triangles as one static world flex, plus a falling box
    xs=np.linspace(-20,20,n); X,Y=np.meshgrid(xs,xs); V=np.stack([X.ravel(),Y.ravel(),np.zeros(X.size)],1)
    F=[]
    for i in range(n-1):
        for j in range(n-1):
            a=i*n+j; F+= [a,a+1,a+n, a+1,a+n+1,a+n]
    xml=f'''<mujoco><option timestep="0.002"/><worldbody><body pos="0 0 0.3"><freejoint/><geom type="box" size=".1 .1 .1"/></body></worldbody>
<deformable><flex name="w" dim="2" body="world" radius="0.001" vertex="{' '.join('%.4f'%v for v in V.ravel())}" element="{' '.join(map(str,F))}"><contact selfcollide="none"/></flex></deformable></mujoco>'''
    return mujoco.MjModel.from_xml_string(xml)
for n in (50,120,200):
    m=model(n); d=mujoco.MjData(m)
    for _ in range(50): mujoco.mj_step(m,d)
    t=time.perf_counter(); 
    for _ in range(500): mujoco.mj_step(m,d)
    step=(time.perf_counter()-t)/500*1e3
    print('verts',m.nflexvert,'elems',m.nflexelem,'step ms %.3f'%step, 'rigid', m.flex_rigid)
