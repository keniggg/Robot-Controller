"""Two frozen RGB-D frames, rigid point registration without declared board metric."""
import os,sys,io,json,hashlib,math,platform
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
import cv2
import rosbag
platform.uname()
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError('offline measurement only')
sys.addaudithook(offline)
D=Path(__file__).resolve().parent
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade'
sys.path.insert(0,str(W/'.runtime'))
import audit_joint_metric_identifiability as metric
OPT=np.eye(4);OPT[:3,:3]=[[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]]
read=lambda p:json.loads(Path(p).read_bytes())
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(name,value):
 with (D/name).open('x') as f:json.dump(value,f,indent=2,ensure_ascii=False,allow_nan=False)
def require(v,s):
 if not v:raise ValueError(s)
def payload(m):
 b=io.BytesIO();m.serialize(b);return b.getvalue()
def statistics(v):
 v=np.asarray(v,dtype=float)
 return {'n':int(v.size),'mean':float(v.mean()),'rms':float(np.sqrt(np.mean(v*v))),'p05':float(np.percentile(v,5)),'p50':float(np.percentile(v,50)),'p95':float(np.percentile(v,95)),'min':float(v.min()),'max':float(v.max())}
def angle(r):return float(np.degrees(np.arccos(np.clip((np.trace(r)-1)*.5,-1.,1.))))
def pose_summary(t):return {'T_camera0_camera1':t.tolist(),'translation_camera0_mm':(1000*t[:3,3]).tolist(),'translation_norm_mm':float(1000*np.linalg.norm(t[:3,3])),'rotation_deg':angle(t[:3,:3])}
def unique(messages,description):
 require(bool(messages),'missing exact-stamp '+description)
 by={}
 for m in messages:by.setdefault(hashlib.sha256(payload(m)).hexdigest(),m)
 require(len(by)==1,'different serialized exact-stamp '+description+' messages')
 return next(iter(by.values())),{'identical_records':len(messages),'serialized_sha256':next(iter(by))}
def plane(points,scale):
 use=np.ones(len(points),dtype=bool);history=[]
 for iteration in range(4):
  require(int(use.sum())>=100,'too few inlier board-depth pixels')
  q=points[use];center=q.mean(axis=0);z=q-center;eig,vectors=np.linalg.eigh(z.T@z/len(q));normal=vectors[:,0]
  if normal[2]<0:normal=-normal
  residual=(points-center)@normal;median=float(np.median(residual));mad=float(np.median(np.abs(residual-median)));cut=max(3.5*1.4826*mad,2.*scale)
  use=np.abs(residual-median)<=cut
  history.append({'iteration':iteration,'inliers_next':int(use.sum()),'median_m':median,'mad_m':mad,'cut_m':cut})
 q=points[use];center=q.mean(axis=0);z=q-center;eig,vectors=np.linalg.eigh(z.T@z/len(q));normal=vectors[:,0]
 if normal[2]<0:normal=-normal
 offset=float(normal@center)
 return normal,offset,{'normal_optical':normal.tolist(),'offset_m':offset,'center_optical_m':center.tolist(),'eigenvalues_m2':eig.tolist(),'inlier_pixels':int(use.sum()),'input_pixels':int(len(points)),'inlier_absolute_residual_mm':statistics(1000*np.abs((q-center)@normal)),'trimming':history}
def registration(p0,p1):
 a=p0.mean(axis=0);b=p1.mean(axis=0);u,s,vh=np.linalg.svd((p0-a).T@(p1-b));rot=vh.T@np.diag([1.,1.,np.linalg.det(vh.T@u.T)])@u.T
 require(s[1]>1e-9,'collinear board corner points')
 t=b-rot@a;H=np.eye(4);H[:3,:3]=rot;H[:3,3]=t
 err=p0@rot.T+t-p1
 return H,{'rotation_determinant':float(np.linalg.det(rot)),'cross_covariance_singular_values_m2':s.tolist(),'point_residual_mm':statistics(1000*np.linalg.norm(err,axis=1)),'residual_xyz_mm':(1000*err).tolist(),'scale_applied':1.0}
def distances(points,ids,columns):
 by={v:i for i,v in enumerate(ids)};vals={'horizontal':[],'vertical':[]}
 for v in ids:
  if v%columns<columns-1 and v+1 in by:vals['horizontal'].append(1000*np.linalg.norm(points[by[v+1]]-points[by[v]]))
  if v+columns in by:vals['vertical'].append(1000*np.linalg.norm(points[by[v+columns]]-points[by[v]]))
 return {k:{'distance_mm':statistics(v),'relative_to_declared_15mm_pct':statistics(100*(np.array(v)/15.-1))} for k,v in vals.items()}
def main():
 cv2.setNumThreads(1);p=read(D/'FROZEN_PLAN.json');binding=read(D/'CANONICAL_BINDING.json')
 require(sha(D/'FROZEN_PLAN.json')==binding['plan_sha256'],'plan changed')
 require(sha(binding['park_candidate_path'])==binding['park_candidate_sha256'],'PARK changed')
 frames=[];artifacts=[]
 for index,(fr,cr) in enumerate(zip(p['frames'],binding['frames'])):
  require(sha(fr['geometry_path'])==fr['geometry_sha256'],'geometry changed')
  require(sha(cr['canonical_path'])==cr['sha256'],'canonical changed')
  g=read(fr['geometry_path']);c=read(cr['canonical_path']);stamp=fr['stamp_ns'];accepted=fr['accepted_stamp_ns']
  require(c['stamp_ns']==g['source_stamp_ns']==stamp and c['accepted_stamp_ns']==accepted,'canonical frame identity mismatch')
  require(np.max(abs(np.asarray(c['q_rad'])-g['accepted_positions_rad'][:6]))<1e-12,'canonical joints differ')
  if 'source_sha256' in c:require(c['source_sha256']==fr['geometry_sha256'],'baseline canonical source hash')
  elif 'sources' in c:require(c['sources'].get(fr['geometry_path'])==fr['geometry_sha256'],'canonical source geometry hash')
  cp=g['camera_parameters'];profile=cp['runtime_profile'];K=profile['geometry_intrinsics'];quality=g['quality'];cm=quality['camera_model']
  require(K==cm['color_intrinsics']==fr['K'],'SDK color geometry intrinsics mismatch')
  require(K['model']=='none' and K['coeffs']==[0.]*5,'requires the actual rectified pinhole domain')
  require(profile['alignment']=={'enabled':True,'target_stream':'color'} and profile['rectification']['enabled'],'depth/color alignment/rectification missing')
  require(quality['camera_model_fingerprint']==fr['camera_model_fingerprint'],'camera geometry fingerprint changed')
  require(cm['sdk_version']=='2.56.5','unexpected recorded SDK')
  scale=profile['depth_scale_m_per_unit'];require(scale==cp['depth_scale']==fr['depth_scale'],'scale mismatch')
  matches={'rgb':[],'depth':[],'accepted':[]}
  topics=['/bounded_response/snapshot_rgb','/bounded_board/snapshot_depth','/alicia_d/accepted_joint_states']
  with rosbag.Bag(fr['bag_path']) as bag:
   for topic,msg,_ in bag.read_messages(topics=topics):
    if topic==topics[2]:
     if msg.header.stamp.to_nsec()==accepted:matches['accepted'].append(msg)
    elif msg.header.stamp.to_nsec()==stamp:matches['rgb' if topic==topics[0] else 'depth'].append(msg)
  rgb,ri=unique(matches['rgb'],'RGB');depth,di=unique(matches['depth'],'depth');joint,ji=unique(matches['accepted'],'accepted joint')
  qmap=dict(zip(joint.name,joint.position));q=[qmap['Joint'+str(j)] for j in range(1,7)]
  require(np.max(abs(np.array(q)-g['accepted_positions_rad'][:6]))<1e-12,'accepted feedback differs')
  require(joint.header.frame_id=='sdk_measured','joint source frame mismatch')
  for msg in [rgb,depth]:require((msg.width,msg.height,msg.header.frame_id)==(K['width'],K['height'],'camera_link'),'RGB-D shape/frame mismatch')
  require(rgb.encoding in ('rgb8','bgr8') and depth.encoding=='16UC1' and not depth.is_bigendian,'RGB-D encodings mismatch')
  require(hashlib.sha256(bytes(rgb.data)).hexdigest()==c.get('rgb_sha256',c.get('rgb_payload_sha256')),'RGB payload does not match canonical corners')
  z=np.frombuffer(depth.data,dtype='<u2').reshape(depth.height,depth.step//2)[:,:depth.width].astype(np.float64)*scale
  uv=np.asarray(c['source_uv'],dtype=float);ids=list(map(int,c['corner_ids']))
  require(len(ids)==len(set(ids))==len(uv)>=35,'corner identities insufficient/duplicate')
  require(np.isfinite(uv).all() and np.all(uv>=0) and np.all(uv[:,0]<K['width']) and np.all(uv[:,1]<K['height']),'corner coordinates invalid')
  mask=np.zeros(z.shape,dtype=np.uint8);hull=cv2.convexHull(uv.astype(np.float32));cv2.fillConvexPoly(mask,np.rint(hull[:,0,:]).astype(np.int32),1)
  mask=cv2.erode(mask,np.ones((11,11),np.uint8),iterations=1)>0
  yy,xx=np.mgrid[0:z.shape[0],0:z.shape[1]];rays=np.stack([(xx-K['cx'])/K['fx'],(yy-K['cy'])/K['fy'],np.ones_like(xx)],axis=2)
  valid=mask&np.isfinite(z)&(z>0);require(int(valid.sum())>=100,'insufficient valid hull depth')
  points=rays[valid]*z[valid,None];normal,offset,fit=plane(points,scale)
  r=np.column_stack([(uv[:,0]-K['cx'])/K['fx'],(uv[:,1]-K['cy'])/K['fy'],np.ones(len(uv))]);den=r@normal;require(np.all(den>0),'corner rays parallel/backward')
  corners=r*(offset/den)[:,None]
  fit.update({'roi_pixel_count':int(mask.sum()),'roi_valid_depth_pixels':int(valid.sum()),'valid_fraction':float(valid.sum()/mask.sum()),'hull_uv':hull[:,0,:].tolist(),'depth_scale_m_per_unit':scale,'RGB_record':ri,'depth_record':di,'accepted_record':ji,'stamp_ns':stamp,'accepted_stamp_ns':accepted,'geometry_fingerprint':fr['camera_model_fingerprint'],'sdk_version':cm['sdk_version'],'geometry_activation_stamp_ns':profile['geometry_activation_stamp_ns'],'K':K,'device':profile['device']})
  frames.append({'geometry':g,'canonical':c,'plane':fit,'ids':ids,'uv':uv,'points_optical':corners,'points_link':corners@OPT[:3,:3].T})
  np.savez_compressed(D/('frame%d_measurement.npz'%index),ids=np.array(ids),uv=uv,depth_corners_optical=corners,depth_corners_link=corners@OPT[:3,:3].T,roi_mask=mask,robust_plane_normal=normal,robust_plane_offset=np.array(offset))
  artifacts.append({'frame':index,'identity':fit,'neighbor_distances':distances(corners,ids,int(quality['board_size'][0])-1)})
  print('FRAME',index,'stamp',stamp,'plane_pixels',len(points),'inliers',fit['inlier_pixels'],flush=True)
 a,b=frames
 require(a['plane']['geometry_fingerprint']==b['plane']['geometry_fingerprint'] and a['plane']['geometry_activation_stamp_ns']==b['plane']['geometry_activation_stamp_ns'],'mixed geometry generation')
 require(a['plane']['device']==b['plane']['device'],'device mismatch')
 common=sorted(set(a['ids'])&set(b['ids']));require(len(common)>=20,'few common IDs')
 pa=np.array([a['points_link'][a['ids'].index(i)] for i in common]);pb=np.array([b['points_link'][b['ids'].index(i)] for i in common])
 H,reg=registration(pa,pb);Tdepth=np.linalg.inv(H)
 ba,bb=[np.array(f['canonical']['T_camera_board']) for f in frames];Tmono=ba@np.linalg.inv(bb)
 urdf=Path(p['frames'][0]['geometry_path']).parent/'robot_description.urdf'
 fk=metric.MetricFk(urdf.read_text());require(fk.sha=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0','model mismatch')
 As=[fk(np.array(f['geometry']['accepted_positions_rad'][:6])) for f in frames]
 for A,f in zip(As,frames):require(np.max(abs(A-np.array(f['geometry']['T_base_tool'])))<1e-9,'independent FK differs')
 Xs={'deployed':np.array(a['geometry']['T_tool_camera']),'PARK':np.array(read(binding['park_candidate_path'])['X_tool_camera_link'])}
 require(np.max(abs(Xs['deployed']-np.array(b['geometry']['T_tool_camera'])))<1e-12,'deployed handeye changed')
 motions={'depth_correspondences':Tdepth,'monocular_PnP':Tmono}
 for name,x in Xs.items():motions['joint_FK_'+name]=np.linalg.inv(As[0]@x)@(As[1]@x)
 comparison={}
 for name,T in motions.items():
  predicted=pa@np.linalg.inv(T)[:3,:3].T+np.linalg.inv(T)[:3,3]
  comparison[name]={**pose_summary(T),'versus_depth_translation_vector_difference_mm':float(np.linalg.norm(T[:3,3]-Tdepth[:3,3])*1000),'versus_depth_rotation_difference_deg':angle(Tdepth[:3,:3].T@T[:3,:3]),'predicting_depth_corner_positions_residual_mm':statistics(1000*np.linalg.norm(predicted-pb,axis=1))}
 result={'plan_sha256':sha(D/'FROZEN_PLAN.json'),'canonical_binding_sha256':sha(D/'CANONICAL_BINDING.json'),'script_sha256':sha(__file__),'common_corner_ids':common,'frames':artifacts,'registration':reg,'camera_motion_direction':'Pose of camera1 expressed in camera0, T_camera0_camera1. Rigid points fit solves camera1_from_camera0; inverse is reported. All poses use camera_link.','motions':comparison,'dependencies':{'python':sys.version,'numpy':np.__version__,'opencv':cv2.__version__},'limitations':'Depth-plane intersections depend on SDK depth scale, K, alignment/rectification and board planarity. These are not independent metrology truth. Declared15mm is used solely for reported neighbor-distance comparison. No handeye fit or depth rescaling.','physical_commands':0,'fit_handeye_calls':0,'full_bag_hash_recomputed':False}
 save('RESULTS.json',result)
 print('REGISTRATION',json.dumps(reg['point_residual_mm']),flush=True)
 for name,m in comparison.items():print('MOTION',name,m['translation_norm_mm'],m['rotation_deg'],'delta_from_depth',m['versus_depth_translation_vector_difference_mm'],m['versus_depth_rotation_difference_deg'],flush=True)
if __name__=='__main__':
 try:main()
 except Exception as e:
  save('failure.json',{'type':type(e).__name__,'message':str(e),'physical_commands':0,'fit_handeye_calls':0})
  raise
