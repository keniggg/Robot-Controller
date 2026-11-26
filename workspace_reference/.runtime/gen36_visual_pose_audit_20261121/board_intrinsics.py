"""Camera-only calibration check from frozen ChArUco corners, no robot use in fitting."""
import json
from pathlib import Path
import sys
import hashlib
import cv2
import numpy as np

root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
indir=root/'gen36_handeye_refit_crosscheck_20261121_a01/inputs'
out=Path(sys.argv[1]);cv2.setNumThreads(1)
rows=[];sources={}
for i in range(1,6):
    p=indir/f'station{i}.json';d=json.loads(p.read_text())
    sources[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
    good=[r for r in d['rows'] if r['qualified_rgb']]
    by_id={}
    for r in good:
        for ident,uv in zip(r['corner_ids'],r['observed_corners_uv']):by_id.setdefault(ident,[]).append(uv)
    ids=sorted(k for k,v in by_id.items() if len(v)>=len(good)//2)
    uv=np.array([np.median(by_id[k],axis=0) for k in ids],dtype=np.float32)
    xyz=np.array([[(k%11+1)*.015,(k//11+1)*.015,0.] for k in ids],dtype=np.float32)
    cp=d['camera_parameters'];K=np.array([[cp['fx'],0.,cp['cx']],[0.,cp['fy'],cp['cy']],[0.,0.,1.]])
    rows.append(dict(obj=xyz,uv=uv,T=np.array(good[0]['T_optical_board']),
                     A=np.array(good[0]['T_base_optical']),ids=ids))
K0=K.copy()
def rotdeg(R):return float(np.rad2deg(np.linalg.norm(cv2.Rodrigues(R)[0])))
def pose(r,K,dist):
    ok,rv,t=cv2.solvePnP(r['obj'],r['uv'],K,dist,flags=cv2.SOLVEPNP_ITERATIVE)
    assert ok
    T=np.eye(4);T[:3,:3]=cv2.Rodrigues(rv)[0];T[:3,3]=t[:,0]
    projected=cv2.projectPoints(r['obj'],rv,t,K,dist)[0][:,0]
    return T,float(np.sqrt(np.mean(np.sum((projected-r['uv'])**2,axis=1))))
def eval(K,dist):
    pp=[pose(r,K,dist) for r in rows];comparisons=[]
    for i in range(5):
        for j in range(i+1,5):
            C0,C1=pp[i][0],pp[j][0]
            visual=rotdeg(C1[:3,:3]@C0[:3,:3].T)
            robot=rotdeg(rows[i]['A'][:3,:3].T@rows[j]['A'][:3,:3])
            comparisons.append(dict(pair=[i+1,j+1],visual_angle_deg=visual,
                                    robot_angle_deg=robot,difference_deg=robot-visual))
    return dict(K=K.tolist(),distortion=dist.ravel().tolist(),rms_px=[x[1] for x in pp],
                T_optical_board=[x[0].tolist() for x in pp],pairs=comparisons)
baseline=eval(K0,np.zeros(5))
for r,p in zip(rows,baseline['T_optical_board']):
    assert rotdeg(np.asarray(p)[:3,:3]@r['T'][:3,:3].T)<.2
variants=[]
flags=cv2.CALIB_USE_INTRINSIC_GUESS|cv2.CALIB_ZERO_TANGENT_DIST|cv2.CALIB_FIX_K1|cv2.CALIB_FIX_K2|cv2.CALIB_FIX_K3
for omitted in [None,0,1,2,3,4]:
    train=[r for i,r in enumerate(rows) if i!=omitted]
    rms,K,dist,rv,t=cv2.calibrateCamera([r['obj'] for r in train],[r['uv'] for r in train],
                       (653,489),K0.copy(),np.zeros(5),flags=flags,
                       criteria=(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,200,1e-10))
    r=eval(K,dist);r.update(train_rms=rms,omitted_station=None if omitted is None else omitted+1)
    variants.append(r)
    print('omit',r['omitted_station'],'K',K[0,0],K[1,1],K[0,2],K[1,2],
          'rms',rms,'pair24',r['pairs'][5],flush=True)
result=dict(baseline=baseline,variants=variants,sources=sources,point_counts=[len(r['ids']) for r in rows],
  method='Median corners per physical pose; first principles pinhole f_x f_y c_x c_y fit; rectified distortion fixed zero. No robot input to camera fit.',
  limits='Five physical poses. Board scale and rigidity assumed. Leave-one-view-out pose still solved on that view; low reprojection alone is not independent intrinsic truth.',
  physical_steps=0,opencv=cv2.__version__)
with out.open('x') as h:json.dump(result,h,indent=2,allow_nan=False)
