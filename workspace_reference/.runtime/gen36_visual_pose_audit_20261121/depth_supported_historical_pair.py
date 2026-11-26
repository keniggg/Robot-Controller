from pathlib import Path
import ast,hashlib,itertools,json,math,os
import cv2,numpy as np,rosbag,pyrealsense2 as sdk
cv2.setNumThreads(1)
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
A=M/'gen36_offline_resume_20261121_a02/manual_pixel_center_recompute.json'
assert hashlib.sha256(A.read_bytes()).hexdigest()=='0dcd62eba0722072e7a6200fd61c4e3dd84e987611458a41584e8b2b4555d376'
corrected=json.loads(A.read_text())['stations']
src=W/'.runtime/analyze_depth_supported_board_motion.py'
sel=[x for x in ast.parse(src.read_text()).body if isinstance(x,ast.FunctionDef) and x.name in ('fit_plane','rigid')]
exec(compile(ast.Module(body=sel,type_ignores=[]),str(src),'exec'))
assert sdk.__version__=='2.56.5'
def rays(uv,K):
 return np.column_stack(((uv[:,0]-K['cx'])/K['fx'],(uv[:,1]-K['cy'])/K['fy'],np.ones(len(uv))))
def angle(R):
 return float(np.rad2deg(np.arctan2(.5*np.linalg.norm([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]]),.5*(R.trace()-1))))
def quant(x):return np.round(np.percentile(x,[0,50,95,100]),6).tolist()
from alicia_flexible_grasp.vision.rgbd_rectification import PairedPinholeRectification
import sys,csv
OUT=Path(sys.argv[1]); assert OUT.is_dir()
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for buf in iter(lambda:f.read(2**20),b''):h.update(buf)
 return h.hexdigest()
sources={str(p):sha(p) for p in [A,src,W/'tools/with_local_realsense_sdk.sh',Path(sdk.__file__),Path(__file__),W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/rgbd_rectification.py']}; summary={}; details=[];audit=[]
res={};F={}
for idx in (2,4):
 st=corrected[idx-1];d=json.loads(Path(st['source']).read_text());p=Path(d['capture'])/'arrival.bag'
 assert sha(p)==d['bag_sha256'];sources[str(p)]=d['bag_sha256'];sources[st['source']]=sha(Path(st['source']))
 cam=d['camera_parameters'];pr=cam['runtime_profile'];rec=pr['rectification'];K=pr['geometry_intrinsics'];assert K==rec['output_intrinsics'] and K['model']=='none' and all(c==0 for c in K['coeffs'])
 if not F:
  rm=PairedPinholeRectification(rec['source_intrinsics'],sdk)
  assert rm.contract['depth_forward_map_sha256']==rec['depth_forward_map_sha256']
  raw=rec['source_intrinsics'];intr=sdk.intrinsics();intr.width,intr.height,intr.fx,intr.fy,intr.ppx,intr.ppy=raw['width'],raw['height'],raw['fx'],raw['fy'],raw['cx'],raw['cy'];intr.coeffs=raw['coeffs'];intr.model=getattr(sdk.distortion,raw['model'])
  uv=np.stack(np.meshgrid(np.arange(intr.width),np.arange(intr.height)),axis=-1).reshape(-1,2)
  unit=np.asarray([sdk.rs2_deproject_pixel_to_point(intr,p.tolist(),1.) for p in uv]);xy=np.column_stack((np.rint(K['fx']*unit[:,0]+K['cx']),np.rint(K['fy']*unit[:,1]+K['cy']))).astype(int);F['rays']=np.full((K['height'],K['width'],3),np.nan);F['rays'][xy[:,1],xy[:,0]]=unit;F['sha']=rec['depth_forward_map_sha256']
 assert F['sha']==rec['depth_forward_map_sha256']
 by={r['source_stamp_ns']:r for r in st['rows']};out={}
 with rosbag.Bag(str(p),'r') as bag:
  for _,m,_ in bag.read_messages(topics=['/supervisor/camera/depth/image_raw']):
   ns=m.header.stamp.to_nsec()
   if ns not in by:continue
   assert ns not in out and m.encoding=='16UC1' and not m.is_bigendian
   D=np.frombuffer(m.data,'<u2').reshape(m.height,m.step//2)[:,:m.width];assert D.shape==(K['height'],K['width'])
   r=by[ns];uv=np.asarray(r['observed_corners_uv_corrected']);mask=np.zeros(D.shape,np.uint8);cv2.fillConvexPoly(mask,np.rint(cv2.convexHull(uv.astype(np.float32))).astype(np.int32),1);mask=cv2.erode(mask,np.ones((9,9),np.uint8))
   yy,xx=np.where(mask);z=D[yy,xx]*cam['depth_scale'];sub=(xx%2==0)&(yy%2==0)&(z>.03)&(z<1.);xx,yy,z=xx[sub],yy[sub],z[sub];xyz=F['rays'][yy,xx]*z[:,None];assert np.isfinite(xyz).all()
   train=((xx//16+yy//16)%2)==0;n,b,meta=fit_plane(xyz[train]);rt=rays(uv,K);points=(-b/(rt@n))[:,None]*rt
   T=np.array(r['T_optical_board_corrected']);RP=T[:3,:3];out[ns]=(dict(zip(r['corner_ids'],points)),RP,n,np.percentile(abs(xyz[~train]@n+b)*1000,95),meta['inlier_fraction'],angle(np.eye(3)))
   details.append(dict(station=idx,stamp_ns=ns,corner_ids=r['corner_ids'],pixels_corrected=uv.tolist(),train_points=int(sum(train)),holdout_points=int(sum(~train)),plane_normal=n.tolist(),plane_offset_optim_m=float(b),train_inliers=meta['inlier_fraction'],holdout_abs_p95_mm=out[ns][3],intersections_m=points.tolist(),corrected_PnP_rotation=RP.tolist(),fingerprint=d['geometry_fingerprint']))
 assert set(out)==set(by);res[idx]=out;print('station',idx,'frames',len(out),'validation_abs_p95_mm min/median/p95/max',quant([v[3] for v in out.values()]),'ransac_inliers',quant([v[4] for v in out.values()]),'normals_vs_rgb_deg',quant([np.rad2deg(np.arccos(np.clip(abs(v[2]@v[1][:,2]),0,1))) for v in out.values()]),flush=True)
rows=[]
for (stamp2,a),(stamp4,b) in itertools.product(res[2].items(),res[4].items()):
 ids=sorted(set(a[0])&set(b[0]));assert len(ids)>=6;T,m=rigid([a[0][i] for i in ids],[b[0][i] for i in ids]);rgb=b[1]@a[1].T;rows.append([angle(T[:3,:3]),angle(rgb),angle(rgb.T@T[:3,:3]),m['rms_mm'],len(ids)])
 audit.append([stamp2,stamp4,*rows[-1]])
print('pairs',len(rows),'angle_depth_rgb_and_actual_rot_error_deg_rigid_rms_mm_common_ids',list(map(quant,np.array(rows).T)))
with (OUT/'per_frame.json').open('x') as f:json.dump(details,f,allow_nan=False)
with (OUT/'per_pair.csv').open('x',newline='') as f:
 w=csv.writer(f);w.writerow(['station2_stamp_ns','station4_stamp_ns','depth_angle_deg','PnP_angle_deg','depth_minus_PnP_so3_disagreement_deg','rigid_rmse_mm','matched_ids']);w.writerows(audit)
fk=angle(np.array(corrected[1]['rows'][0]['T_base_optical'])[:3,:3].T @ np.array(corrected[3]['rows'][0]['T_base_optical'])[:3,:3])
for st in [corrected[1],corrected[3]]:
 assert all(np.allclose(r['T_base_optical'],st['rows'][0]['T_base_optical'],atol=1e-8,rtol=0) for r in st['rows'])
d,r,e,m,n=np.asarray(rows).T
with (OUT/'summary.json').open('x') as f:json.dump(dict(source_sha256=sources,method='Fixed archive at manual stations 2 and 4, all originally qualified frames. Board-interior camera Z16 physical points paired to recovered native SDK rays. Use original 1.5mm RANSAC, interleaved 16x16 pixel blocks for fitting and separate spatial validation. Rays of common ChArUco IDs intersect the measured planes, and fit proper rigid motion by SVD. Shared D405 intrinsics, registration and RGB corner IDs prevent this being independent external metrology.',observed_counts={'station2':len(res[2]),'station4':len(res[4]),'correlated_pairs':len(rows)},fk_measured_angle_deg=fk,quantiles='min median p95 max',depth_deg=quant(d),pnp_deg=quant(r),relative_rotations_disagreement_deg=quant(e),fk_minus_depth_median_deg=fk-float(np.median(d)),fk_minus_pnp_median_deg=fk-float(np.median(r)),rigid_rmse_mm=quant(m),matched_ids=quant(n),depth_holdout_p95_across_frames_mm={str(k):quant([i[3] for i in v.values()]) for k,v in res.items()},device_access=False,production_change=False),f,indent=2,allow_nan=False)
