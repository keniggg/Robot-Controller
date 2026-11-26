from pathlib import Path
import json,os,hashlib
import numpy as np, cv2
cv2.setNumThreads(1)
P=Path(__file__).parent;root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
review=root/'gen5_camera_arm_parameters_review_20261122_a01';can=root/'gen36_offline_resume_20261121_a02';sha=lambda x:hashlib.sha256(x).hexdigest();files={}
def read(f,h=None):
 f=Path(f);data=f.read_bytes();files[str(f)]=sha(data)
 if h:assert files[str(f)]==h
 return json.loads(data)
def input_hash_check(d,key):
 for f,h in d[key].items(): read(f,h)
hist=read(review/'camera/board_report.json');ind=read(review/'crosschecks/intrinsics.json');input_hash_check(hist,'files');input_hash_check(ind,'sources')
meta=read(next(k for k in hist['files'] if k.endswith('/meta.json')))
newstation=Path(read('/tmp/gen5_after_recenter_latest_vs_origin.json')['second'])
current=read(newstation/'camera.json')['runtime_profile']
current_end=read(newstation/'camera_end.json')['runtime_profile']
keys=['sdk_version','device','geometry_intrinsics','color_intrinsics','native_depth_intrinsics','rectification','depth_to_color_extrinsics','alignment']
flags=lambda a,b:{k:a.get(k)==b.get(k) for k in keys}
assert all(flags(current,current_end).values()) and all(flags(meta,current).values())
frame_summary=read(newstation/'station_summary.json'); camera_frames=read(newstation/'station_frames.json');current_fp={r['quality']['camera_model_fingerprint'] for r in camera_frames}
assert len(current_fp)==1
board=read(can/'manual_pixel_center_recompute.json')
old=read(root/'gen36_handeye_refit_crosscheck_20261121_a01/inputs/station1.json')
rule=old['board'];assert rule['squares']==[12,9] and rule['square_m']==.015 and rule['marker_m']==.01125
O=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
seen={}; pts={};runnable={}
def station(group,name,rows,nskey,idkey,pixkey,posekey,opt,fp,scale):
 rows=sorted(rows,key=lambda r:r[nskey]); mid=rows[len(rows)//2];uv=np.asarray(mid[pixkey]);ids=mid[idkey];assert len(ids)==len(set(ids))==len(uv)
 T=np.array(mid[posekey]);R=opt@T[:3,:3];t=opt@T[:3,3]
 seen.setdefault(group,[]).append({'name':name,'n_frames':len(rows),'representative_stamp':mid[nskey], 'IDs':len(ids),'activation_fingerprint':fp,'detector_scale':scale,'tilt_deg':float(np.rad2deg(np.arccos(np.clip(abs(R[2,2]),-1,1)))),'center_depth_m':float(t[2]+R[2,0]*.09+R[2,1]*.0675)})
 pts.setdefault(group,[]).append(uv.astype('f'))
for s in board['stations']:
 src=read(s['source'],board['sources_sha256'][s['source']]);assert all(flags(src['camera_parameters']['runtime_profile'],meta).values())
 station('manual_pixel_center_corrected',s['station'],s['rows'],'source_stamp_ns','corner_ids','observed_corners_uv_corrected','T_optical_board_corrected',np.eye(3),s['geometry_fingerprint'],s['scale'])
 station('archived_nine_unmodified',s['station'],[r for r in src['rows'] if r['qualified_rgb']],'source_stamp_ns','corner_ids','observed_corners_uv','T_optical_board',np.eye(3),s['geometry_fingerprint'],s['scale'])
plan=read(can/'canonical_refit_plan.json')
for f in sorted((can/'canonical_c01_c35').glob('station_c*.json'))+sorted((can/'canonical_c37_c43').glob('station_c*.json')):
 d=read(f,plan['inputs'][str(f)]); assert d['status']=='qualified'
 geomfile=next(k for k in d['sources'] if k.endswith('_geometry.json'));geom=read(geomfile,d['sources'][geomfile]);assert all(flags(geom['camera_parameters']['runtime_profile'],meta).values())
 assert d['source_pixel_mapping']=='(scaled+0.5)/scale-0.5+crop_offset'
 station('canonical_auto',d['index'],d['rows'],'stamp_ns','corner_ids','observed_corners_uv','T_camera_board',O.T,d['camera_model_fingerprint'],3.)
b=read(root/'gen5_covered_poses_20261122_b01/analysis/board_rgb/board_epi.json')
for s in b['frozen_exposures']:
 if s['name']=='J5_return_snapshot':continue
 station('archived_nine_unmodified',s['name'],[s],'source_stamp_ns','charuco_ids','actual_pixel_xy','T_opt_board',np.eye(3),s['camera_fingerprint'],None)
def summary(pointsets,mdata):
 uv=np.concatenate(pointsets);lo=np.min(uv,axis=0);hi=np.max(uv,axis=0)
 hull=cv2.convexHull(uv); corners=np.zeros((489,653),bool)
 cells=set((min(7,int(x*8/653)),min(5,int(y*6/489))) for x,y in uv)
 return dict(unique_stations=len(pointsets),available_exposures=sum(s['n_frames'] for s in mdata),representative_corners=len(uv),xy_bbox=[lo.tolist(),hi.tolist()],hull_frac_rectangular_canvas=cv2.contourArea(hull)/653/489,occupied_8x6_bins=len(cells),bin_indices=sorted([list(s) for s in cells]),tilt_range_deg=[min(s['tilt_deg'] for s in mdata),max(s['tilt_deg'] for s in mdata)],tilt_median_deg=float(np.median([s['tilt_deg'] for s in mdata])),depth_range_m=[min(s['center_depth_m'] for s in mdata),max(s['center_depth_m'] for s in mdata)])
tab={g:summary(pts[g],seen[g]) for g in seen}
tab['corrected_47']=summary(pts['manual_pixel_center_corrected']+pts['canonical_auto'],seen['manual_pixel_center_corrected']+seen['canonical_auto']);assert tab['archived_nine_unmodified']['representative_corners']==650
out=dict(files=files,groups=seen,coverage=tab,current_vs_old_optics=flags(meta,current),current_frame_geometry_fingerprints=list(current_fp),camera_serial=current['device'],current_exposures=len(camera_frames),current_stored_rgb_frames=frame_summary['archived'],current_summary_topics=frame_summary['bag_topics'],current_explicit_corner_lists=any(any(k in r for k in ['actual_pixel_xy','observed_corners_uv','charuco_ids','corner_ids']) for r in camera_frames),current_activation_stamp_ns=current['geometry_activation_stamp_ns'],earlier_activation_stamp_ns=meta['geometry_activation_stamp_ns'],historical_fit_all9=hist['all_9'],historical5_angles=ind['station2_4_fixed_board_angle_deg'],board_source=str(root/'gen36_handeye_refit_crosscheck_20261121_a01/inputs/station1.json'),board=rule)
assert not out['current_explicit_corner_lists']
task=read(next(k for k in hist['files'] if k.endswith('/lease_matches.json')))[1]
out['gen5_landmark_coverage']={}
for g,stack in [('nine',pts['archived_nine_unmodified']),('corrected47',pts['manual_pixel_center_corrected']+pts['canonical_auto'])]:
 hull=cv2.convexHull(np.concatenate(stack))
 out['gen5_landmark_coverage'][g]={}
 for key in ['seed_landmarks_src','seed_landmarks_dst']:
  uv=np.asarray(task[key]); distances=[float(cv2.pointPolygonTest(hull,tuple(map(float,v)),True)) for v in uv]
  mesh=np.concatenate(stack); nearest=np.sqrt(((mesh[None,:,:]-uv[:,None,:])**2).sum(axis=2)).min(axis=1)
  out['gen5_landmark_coverage'][g][key]=dict(inside=sum(q>=0 for q in distances),n=len(uv),signed_hull_distance_px=distances,nearest_observed_corner_distance_px=nearest.tolist())
with (P/'extended_inventory.json').open('x') as f:json.dump(out,f,indent=2,ensure_ascii=False,allow_nan=False)
for g,s in tab.items(): print(g,{k:v for k,v in s.items() if k!='bin_indices'})
print('current fingerprints',out['current_frame_geometry_fingerprints'],out['current_exposures'],out['current_stored_rgb_frames'],out['current_summary_topics'])
