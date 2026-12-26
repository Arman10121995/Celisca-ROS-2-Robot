import sys,glob,cv2
sys.path.insert(0,'src/robot_lab_algorithms')
from robot_lab_algorithms import camera_calibration as c
cv2.setNumThreads(1)
R='/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/'
on=c.corners_on_grid
for check in (False,True):
    c.corners_on_grid = on if check else (lambda *a: True)
    for d in sorted(glob.glob(R+'calibration[23]/frames_*')):
        k=c.ChessboardCalibrator((8,6),.04,min_views=15,max_views=150,min_difference=.05); o=[]
        for f in sorted(glob.glob(d+'/*.png')): o.append(k.add(cv2.imread(f,0)))
        r=k.calibrate('pinhole') if k.ready() else None
        n=d.split('/')[-2]+' '+d.split('frames_')[1].split('_')[0]
        if r is None: print(check,n,{x:o.count(x) for x in set(o)}); continue
        m=r['camera_matrix']; print(check,n,'views',r['views'],'rms %.3f fx %.2f cx %.2f cy %.2f'%(r['rms_px'],m[0,0],m[0,2],m[1,2]))
