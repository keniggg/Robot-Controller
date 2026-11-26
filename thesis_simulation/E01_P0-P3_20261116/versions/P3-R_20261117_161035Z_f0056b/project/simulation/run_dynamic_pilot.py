"""Finite true-MuJoCo dynamic visual experiment: one initialization then actuator inputs only.
No ROS, hardware, external service, original-source write, or state replay during stepping.
"""
import argparse,csv,datetime,hashlib,json,math,os,resource,sys,time,uuid
from pathlib import Path
import xml.etree.ElementTree as ET

PIN='2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea'
K=dict(width=653,height=489,fx=395.7682800292969,fy=395.6027526855469,cx=324.9961242675781,cy=250.833984375,depth_unit='m',depth_dtype='float32')
OBJECTS=[dict(object_id='A_long_box',primitive='box',dimensions_m=[.04,.03,.0125],reference=True),dict(object_id='A_small_box',primitive='box',dimensions_m=[.015,.012,.0125],reference=False),dict(object_id='A_cylinder',primitive='cylinder',dimensions_m=[.02,.02,.0125],reference=False)]
STAGES=['S0','S1','S2','S3','S4']

class CooperativePause(Exception):pass
_SIGNAL_PAUSE_REASON=None

def signal_pause_handler(signum, frame):
 # Latch rather than raise asynchronously in the middle of an NPZ/JSON write.
 # require_active() turns this into CooperativePause at the next safe step/frame.
 global _SIGNAL_PAUSE_REASON
 _SIGNAL_PAUSE_REASON='signal_'+str(signum)+'_cooperative_pause'

def pause_reason(root, epoch=None):
 now_epoch=time.time() if epoch is None else float(epoch)
 if _SIGNAL_PAUSE_REASON:return _SIGNAL_PAUSE_REASON
 latch=Path(root)/'pause_latch.json'
 if latch.exists():
  data=json.loads(latch.read_text())
  if data.get('paused',data.get('latched',True)) is not False:return 'canonical_pause_latch'
 manual=Path(root)/'logs/USER_PAUSE_REQUESTED.json'
 if manual.exists():return 'explicit_user_pause_flag'
 policy=Path(root)/'deadline_policy.json'
 if policy.exists():
  d=json.loads(policy.read_text());limit=d.get('deadline_epoch')
  if d.get('active',True) and limit is not None and now_epoch>=float(limit):return 'user_deadline_reached'
 return None

def require_active(root):
 reason=pause_reason(root)
 if reason:raise CooperativePause(reason)

def now():return datetime.datetime.now(datetime.timezone.utc).isoformat()
def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for c in iter(lambda:f.read(1048576),b''):h.update(c)
 return h.hexdigest()
def save(path,value):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
 with path.open('x',encoding='utf-8') as f:json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def append(stream,value):stream.write(json.dumps(value,ensure_ascii=False,allow_nan=False)+'\n')

def derive(scene,target_path,obj):
 raw=(scene/'model.xml').read_text();root=ET.fromstring(raw);target=root.find(".//body[@name='diagnostic_target']");geom=target.find("geom[@name='target_obb']");oldsize=list(map(float,geom.get('size').split()));inertia=target.find('inertial');density=float(inertia.get('mass'))/(8*math.prod(oldsize))
 if obj['dimensions_m'][2]!=2*oldsize[2]:raise ValueError('source vertical extent must remain unchanged')
 if not obj['reference']:
  x,y,z=obj['dimensions_m'];geom.set('type',obj['primitive'])
  if obj['primitive']=='box':
   geom.set('size',f'{x/2} {y/2} {z/2}');mass=density*x*y*z;I=[mass*(y*y+z*z)/12,mass*(x*x+z*z)/12,mass*(x*x+y*y)/12]
  elif obj['primitive']=='cylinder':
   assert x==y;radius=x/2;geom.set('size',f'{radius} {z/2}');mass=density*math.pi*radius*radius*z;I=[mass*(3*radius*radius+z*z)/12]*2+[mass*radius*radius/2]
  else:raise ValueError('unsupported synthetic object')
  inertia.set('mass',repr(mass));inertia.set('diaginertia',' '.join(map(repr,I)))
 root.find('compiler').set('meshdir',str((scene/'assets').resolve()));target_path.parent.mkdir(parents=True,exist_ok=True)
 with target_path.open('x') as f:f.write(ET.tostring(root,encoding='unicode'))
 return dict(source_model_sha256=PIN,derived_model_sha256=sha(target_path),geometry_source='exact analytic synthetic primitive in MuJoCo; not measured carton CAD',model_precision='simulation-analytic only; hardware geometry/material not validated',object=obj,reference_density_kg_m3=density,vertical_extent_m=2*oldsize[2],robot_physical_parameters_modified=False,solver_or_collision_parameters_modified=False,object_physics_modified=not obj['reference'],yolo_trained_category_claimed=False)

def physical_contract(np,before,after,obj):
 target_id=before.body('diagnostic_target').id;target_geom=before.geom('target_obb').id;checked=[]
 for name in ('nq','nv','nu','njnt','nbody','ngeom','neq','ntendon'):
  if getattr(before,name)!=getattr(after,name):raise ValueError('derived model layout differs '+name)
 for name in ('body_mass','body_inertia','body_pos','body_quat','body_ipos','body_iquat','geom_type','geom_pos','geom_quat','geom_size','geom_friction','geom_solref','geom_solimp','geom_contype','geom_conaffinity','geom_rgba','jnt_range','jnt_axis','jnt_pos','jnt_stiffness','actuator_ctrlrange','actuator_forcerange','actuator_gainprm','actuator_biasprm','eq_data','exclude_signature','dof_damping','dof_armature','dof_frictionloss'):
  a=getattr(before,name);b=getattr(after,name);keep=slice(None)
  if not obj['reference'] and name in ('body_mass','body_inertia','body_ipos','body_iquat'):keep=np.arange(before.nbody)!=target_id
  if not obj['reference'] and name in ('geom_type','geom_size'):keep=np.arange(before.ngeom)!=target_geom
  if not np.array_equal(a[keep],b[keep]):raise ValueError('physical field changed '+name)
  checked.append(name)
 for name in dir(before.opt):
  if name.startswith('_'):continue
  a=getattr(before.opt,name);b=getattr(after.opt,name)
  if isinstance(a,(int,float,np.ndarray)) and not np.array_equal(a,b):raise ValueError('physics option changed '+name)
 return dict(checked_fields=checked,physics_options_unchanged=True)

class Renderer:
 def __init__(self,mj,np,model):
  self.mj,self.np,self.model=mj,np,model;model.vis.global_.offwidth=653;model.vis.global_.offheight=489
  self.rgb=mj.Renderer(model,489,653);old=model.vis.quality.offsamples
  try:model.vis.quality.offsamples=0;self.metric=mj.Renderer(model,489,653)
  finally:model.vis.quality.offsamples=old
  if int(self.metric._mjr_context.offSamples)!=0:raise ValueError('single-sample depth required')
  self.global_r=mj.Renderer(model,480,640);self.target=model.geom('target_obb').id
 def capture(self,d):
  mj,np,m=self.mj,self.np,self.model;self.rgb.update_scene(d,camera='unknown_rgbd');rgb=self.rgb.render().copy();z=self.metric;z.update_scene(d,camera='unknown_rgbd');z.enable_depth_rendering()
  try:depth=z.render().copy().astype(np.float32)
  finally:z.disable_depth_rendering()
  z.enable_segmentation_rendering()
  try:seg=z.render().copy()
  finally:z.disable_segmentation_rendering()
  visible=(seg[:,:,0]==self.target)&(seg[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM));old=int(m.geom_group[self.target])
  if np.any((m.geom_group==5)&(np.arange(m.ngeom)!=self.target)):raise ValueError('projection group occupied')
  try:
   m.geom_group[self.target]=5;option=mj.MjvOption();option.geomgroup[:]=0;option.geomgroup[5]=1;z.update_scene(d,camera='unknown_rgbd',scene_option=option);z.enable_segmentation_rendering()
   try:seg=z.render().copy()
   finally:z.disable_segmentation_rendering()
  finally:m.geom_group[self.target]=old
  projected=(seg[:,:,0]==self.target)&(seg[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM));cam=mj.MjvCamera();cam.type=mj.mjtCamera.mjCAMERA_FREE;cam.lookat[:]=[.18,0,.17];cam.distance=.9;cam.azimuth=135;cam.elevation=-25;self.global_r.update_scene(d,camera=cam);scene=self.global_r.render().copy()
  return rgb,depth,scene,projected,visible
 def close(self):self.rgb.close();self.metric.close();self.global_r.close()

def visibility(np,projected,visible,depth):
 if np.any(visible&~projected):raise ValueError('visible pixels outside isolated projection')
 P=int(projected.sum());V=int(visible.sum());valid=np.isfinite(depth)&(depth>0)&(depth<2);N=int((visible&valid).sum());ratio=V/P if P else None
 state='out_of_fov_or_no_projection' if not P else 'fully_occluded' if not V else 'severe_occlusion' if ratio<.25 else 'partial_occlusion' if ratio<.95 else 'fully_visible'
 border=bool(projected[0].any() or projected[-1].any() or projected[:,0].any() or projected[:,-1].any())
 return dict(projected_pixels=P,visible_pixels=V,object_visibility_gt=ratio,occlusion_ratio=None if ratio is None else 1-ratio,valid_depth_pixels=N,valid_depth_ratio=N/V if V else None,visibility_state=state,projection_scope='in_frame_projected_target_pixels',target_touches_image_border=border,whole_object_visibility_evaluated=False,valid_depth_software_window_m=[0.,2.])

def contacts(mj,np,m,d,tol):
 target=m.body('diagnostic_target').id;support=m.body('detected_support').id;left=m.body('Link7').id;right=m.body('Link8').id;force=np.empty(6);pairs=[];lf=rf=0.;unexpected=[]
 for i in range(d.ncon):
  c=d.contact[i];b1=int(m.geom_bodyid[c.geom1]);b2=int(m.geom_bodyid[c.geom2]);mj.mj_contactForce(m,d,i,force);normal=max(0.,float(force[0]));bodies={b1,b2};name1=m.body(b1).name or 'world';name2=m.body(b2).name or 'world'
  finger=target in bodies and (left in bodies or right in bodies);ground=bodies=={target,support};p=dict(body1=name1,body2=name2,geom1=int(c.geom1),geom2=int(c.geom2),distance_m=float(c.dist),normal_force_n=normal,force_torque_contact_frame=force.tolist(),target_finger=finger,target_support=ground);pairs.append(p)
  if finger and normal>tol and c.dist<=0:
   if left in bodies:lf+=normal
   if right in bodies:rf+=normal
  if c.dist<0 and not finger and not ground:unexpected.append(p)
 return dict(left_force_n=lf,right_force_n=rf,bilateral=lf>tol and rf>tol,any_finger=lf>tol or rf>tol,pairs=pairs,unexpected_robot_contacts=unexpected,force_semantics='MuJoCo numerical contact force, not calibrated electronic-skin force',force_presence_tolerance_n=tol)

class StageTracker:
 def __init__(self,t0,dt,hold_min_s):self.t0=t0;self.dt=dt;self.hold_min_s=hold_min_s;self.first_contact=None;self.first_opening=None;self.first_ctrl_opening=None;self.phase='S0';self.events={'S0':dict(timestamp_sim=t0)};self.hold_streak=0.;self.max_hold_streak=0.;self.confirmed=False
 def update(self,t,source_phase,c,opening,ctrl_opening):
  reasons=[]
  if self.phase=='S0':self.phase='S1';self.events['S1']=dict(timestamp_sim=t);reasons.append('S1')
  if c['any_finger'] and self.first_contact is None:
   self.first_contact=t;self.first_opening=opening;self.first_ctrl_opening=ctrl_opening;self.phase='S2';self.events['S2']=dict(timestamp_sim=t);reasons.append('S2')
  elif self.first_contact is not None and 'S3' not in self.events and (opening<self.first_opening-1e-6 or ctrl_opening<self.first_ctrl_opening-1e-6):
   self.phase='S3';self.events['S3']=dict(timestamp_sim=t);reasons.append('S3')
  holding=source_phase in ['HOLDING','P3R_FIXED_FINAL_HOLD']
  if c['bilateral'] and holding:
   self.hold_streak+=self.dt;self.max_hold_streak=max(self.max_hold_streak,self.hold_streak)
   if 'S4' not in self.events:self.events['S4']=dict(timestamp_sim=t,kind='bilateral_hold_candidate');reasons.append('S4')
   self.phase='S4'
   if not self.confirmed and self.hold_streak+1e-10>=self.hold_min_s:self.confirmed=True;self.events['S4_confirmed']=dict(timestamp_sim=t,bilateral_streak_s=self.hold_streak);reasons.append('S4_confirmed')
  else:self.hold_streak=0.
  return reasons
 def summary(self):return dict(observed_stages={s:self.events.get(s) for s in STAGES},S4_confirmed_event=self.events.get('S4_confirmed'),final_bilateral_hold_streak_s=self.hold_streak,max_bilateral_hold_streak_s=self.max_hold_streak,S4_pass=self.hold_streak+1e-10>=self.hold_min_s,hold_minimum_s=self.hold_min_s,criteria_source='predeclared engineering component criterion, not physical grasp/lift success')

class Videos:
 def __init__(self,cv2,np,path,fps):self.cv2,self.np,self.path,self.fps=cv2,np,path,fps;path.mkdir(parents=True,exist_ok=False);self.writers={};self.rows=[]
 def add(self,rgb,scene,depth_preview,frame_id,t,local_t,phase):
  cv2,np=self.cv2,self.np;images={'scene':scene[:,:,::-1].copy(),'wrist':rgb[:,:,::-1].copy(),'rgbd':np.hstack([rgb[:,:,::-1],depth_preview])}
  for kind,img in images.items():
   img=cv2.copyMakeBorder(img,0,img.shape[0]%2,0,img.shape[1]%2,cv2.BORDER_CONSTANT,value=0);cv2.rectangle(img,(0,0),(img.shape[1],27),(0,0,0),-1);cv2.putText(img,f'P3-R DYNAMIC f={frame_id} sim={t:.3f}s local={local_t:.3f}s {phase}',(6,18),cv2.FONT_HERSHEY_SIMPLEX,.42,(255,255,255),1,cv2.LINE_AA)
   if kind not in self.writers:
    w=cv2.VideoWriter(str(self.path/(kind+'.mp4')),cv2.VideoWriter_fourcc(*'mp4v'),self.fps,(img.shape[1],img.shape[0]));assert w.isOpened();self.writers[kind]=w
   self.writers[kind].write(img)
  self.rows.append(dict(encoded_frame=len(self.rows),source_frame_id=frame_id,timestamp_sim=t,timestamp_sim_local=local_t,phase=phase))
 def close(self):
  for w in self.writers.values():w.release()
  save(self.path/'video_manifest.json',dict(encoded_fps=self.fps,encoded_frame_count=len(self.rows),source_timestamps=self.rows,continuous_regular_sampling=True,extra_event_images_excluded_from_constant_fps_video=True,time_domains={'timestamp_sim':'MuJoCo seconds initialized at recorded230s','timestamp_sim_local':'new trial elapsed simulation seconds'},not_real_time_performance_claim=True,right_bottom_padding_to_even=True))

def depth_preview(cv2,np,depth):
 image=cv2.applyColorMap(np.clip(depth/.6*255,0,255).astype(np.uint8),cv2.COLORMAP_TURBO);image[~(np.isfinite(depth)&(depth>0)&(depth<2))]=0;return image

def put_image(cv2,path,img):
 path.parent.mkdir(parents=True,exist_ok=True)
 if path.exists():raise FileExistsError(str(path))
 if not cv2.imwrite(str(path),img):raise IOError('image write failed '+str(path))

def run_trial(a,root,mj,np,cv2,scene,bank,meta,obj,run_id,source_commit):
 trial=run_id+'_'+obj['object_id'];raw=root/'datasets/raw'/trial;gt=root/'datasets/ground_truth'/trial;processed=root/'datasets/processed'/trial;physics=root/'datasets/physics'/trial;screens=root/'screenshots'/trial
 for p in [raw/'frames',gt/'frames',processed,physics,screens]:p.mkdir(parents=True,exist_ok=False)
 modelpath=root/'project/simulation/derived_models'/(obj['object_id']+'.xml');audit=derive(scene,modelpath,obj);model=mj.MjModel.from_xml_path(str(modelpath));baseline=mj.MjModel.from_xml_path(str(scene/'model.xml'));audit['preserved_physics_contract']=physical_contract(np,baseline,model,obj);save(modelpath.with_suffix('.json'),audit)
 initial=bank['initial_state'];spec=int(meta['state_spec']);d=mj.MjData(model);assert initial.shape==(mj.mj_stateSize(model,spec),);mj.mj_setState(model,d,initial,spec);warm=d.qacc_warmstart.copy();mj.mj_forward(model,d);d.qacc_warmstart[:]=warm;t0=float(d.time);dt=float(model.opt.timestep)
 if abs(dt-.002)>1e-12:raise RuntimeError('pinned timestep changed')
 np.save(raw/'depth_support.npy',np.ones((489,653),bool),allow_pickle=False)
 config={'schema':1,'trial_id':trial,'run_id':run_id,'object':obj,'seed':a.seed,'scope':'true MuJoCo dynamics under historical actuator command replay, not production closed-loop grasp','model_derivation':audit,'camera':K,'camera_support':'ideal full pinhole output raster; not a claimed measured D405 support map','render_fps':a.fps,'physics_dt_s':dt,'source_initialization_time':t0,'initial_state_restore_calls':1,'input_manifest':'inputs/dynamic_controls/input_manifest.json','actuator_input_sha256':meta['inputs_sha256'],'max_hold_extension_s':a.hold_s,'hold_minimum_s':a.hold_minimum_s,'force_presence_tolerance_n':a.force_presence_tol,'force_presence_tolerance_source':'numerical positivity evaluation tolerance, not calibrated skin threshold','source_commit':source_commit,'safety_policy':'unchanged physical solver/collision/actuator model; stop on numerical warnings/nonfinite/range violation or unexpected robot contact; record no-contact failure; no automatic tuning/retry'}
 configpath=root/'project/configs'/(obj['object_id']+'_dynamic.json');save(configpath,config)
 renderer=Renderer(mj,np,model);videos=Videos(cv2,np,root/'videos'/trial,a.fps);tracker=StageTracker(t0,dt,a.hold_minimum_s);rows=[];gtrows=[];frame_id=0;physics_steps=0;forward_calls=1;next_regular=t0;start=time.perf_counter();cpu=time.process_time();warning0=[int(x.number) for x in d.warning];failure=None;frame_costs=[];source_end=float(bank['source_times'][-1]);hold_steps=round(a.hold_s/dt);stepcount=len(bank['ctrl'])+hold_steps;regular_count=0;last_capture_t=None;paused_reason=None;next_command_index=0
 body=model.body('diagnostic_target').id;palm=model.body('Link6').id;camera=model.camera('unknown_rgbd').id
 obsf=(raw/'observations.jsonl').open('x');gtf=(gt/'frames.jsonl').open('x');stepf=(physics/'steps.jsonl').open('x')
 def capture(c,reason,regular,source_phase):
  nonlocal frame_id,regular_count,last_capture_t
  require_active(root)
  begin=time.perf_counter();capture_begin_ns=time.monotonic_ns();capture_begin_utc=now();rgb,depth,scene_rgb,projected,visible=renderer.capture(d);capture_end_ns=time.monotonic_ns();capture_end_utc=now();prefix=f'{frame_id:06d}';paths={k:str((raw/'frames'/(prefix+ext)).relative_to(root)) for k,ext in [('rgb_path','_rgb.png'),('depth_path','_depth.npy'),('scene_path','_scene.png'),('depth_preview_path','_depth_preview.png')]};preview=depth_preview(cv2,np,depth)
  put_image(cv2,root/paths['rgb_path'],rgb[:,:,::-1]);np.save(root/paths['depth_path'],depth,allow_pickle=False);put_image(cv2,root/paths['scene_path'],scene_rgb[:,:,::-1]);put_image(cv2,root/paths['depth_preview_path'],preview)
  actual_t=float(d.time);public=dict(run_id=run_id,trial_id=trial,object_id=obj['object_id'],scene_id=obj['object_id']+'_dynamic_scene',model_id=sha(modelpath),camera_id='unknown_rgbd',frame_id=frame_id,seed=a.seed,timestamp_sim=actual_t,timestamp_sim_local=actual_t-t0,relative_sim_time=actual_t-t0,timestamp_wall=now(),capture_begin_utc=capture_begin_utc,capture_end_utc=capture_end_utc,capture_begin_monotonic_ns=capture_begin_ns,capture_end_monotonic_ns=capture_end_ns,frame_render_wall_seconds=(capture_end_ns-capture_begin_ns)/1e9,output_write_complete_monotonic_ns=time.monotonic_ns(),phase=tracker.phase,source_phase=source_phase,regular_sample=regular,capture_reason=reason,camera_intrinsics=K,depth_support_path=str((raw/'depth_support.npy').relative_to(root)),robot_joint_state=d.qpos[:8].tolist(),gripper_opening_m=float(d.qpos[7]-d.qpos[6]),gripper_command=d.ctrl[-2:].tolist(),time_domains={'timestamp_sim':'MuJoCo source seconds, one230s initialization then real stepping','timestamp_sim_local':'current physical trial elapsed simulation seconds','timestamp_wall':'render completion UTC ISO8601'},frame_age_sim=0.,frame_age_semantics='synchronous ideal acquisition, later degradation/model-delivery layers recorded separately',new_physics_steps_since_initialization=physics_steps,tracking_status=None,tracking_confidence=None,**paths);append(obsf,public)
  v=visibility(np,projected,visible,depth);T=d.cam_xmat[camera].reshape(3,3);camera_point=T.T@(d.xpos[body]-d.cam_xpos[camera]);maskpath=gt/'frames'/(prefix+'_masks.npz');np.savez_compressed(maskpath,target_projected_mask=projected,target_visible_mask=visible)
  truth=dict(frame_id=frame_id,timestamp_sim=actual_t,timestamp_sim_local=actual_t-t0,phase=tracker.phase,source_phase=source_phase,regular_sample=regular,object_pose_gt={'position':d.xpos[body].tolist(),'quaternion_wxyz':d.xquat[body].tolist()},gripper_pose_gt={'position':d.xpos[palm].tolist(),'quaternion_wxyz':d.xquat[palm].tolist()},contact_state_gt={k:c[k] for k in ['left_force_n','right_force_n','bilateral','any_finger','force_semantics','force_presence_tolerance_n']},mask_path=str(maskpath.relative_to(root)),camera_target_distance_m=float(np.linalg.norm(camera_point)),target_in_front=bool(camera_point[2]<0),ideal_target_mask_is_prediction=False,**v);append(gtf,truth);gtrows.append(truth)
  metric=dict(frame_id=frame_id,timestamp_sim=actual_t,timestamp_sim_local=actual_t-t0,phase=tracker.phase,source_phase=source_phase,regular_sample=regular,gripper_opening_m=public['gripper_opening_m'],gripper_command=public['gripper_command'],contact_state_gt=truth['contact_state_gt'],camera_target_distance_m=truth['camera_target_distance_m'],target_in_front=truth['target_in_front'],tracking_status=None,tracking_confidence=None,pose_error_m=None,frame_age_sim=0.,**v);rows.append(metric)
  if regular:videos.add(rgb,scene_rgb,preview,frame_id,actual_t,actual_t-t0,tracker.phase);regular_count+=1
  for tag in reason:
   if tag not in ['S0','S1','S2','S3','S4','S4_confirmed','final','failure','partial_occlusion','severe_occlusion','fully_occluded','out_of_fov_or_no_projection']:continue
   if (screens/(tag+'_metadata.json')).exists():continue
   for kind,img in [('scene',scene_rgb[:,:,::-1]),('rgb',rgb[:,:,::-1]),('depth',preview)]:put_image(cv2,screens/(tag+'_'+kind+'.png'),img)
   panels=[cv2.resize(im,(800,600),interpolation=cv2.INTER_AREA) for im in [scene_rgb[:,:,::-1],rgb[:,:,::-1],preview]];panel=np.hstack(panels);cv2.rectangle(panel,(0,0),(2400,45),(0,0,0),-1);cv2.putText(panel,f'P3-R TRUE DYNAMICS {obj["object_id"]} {tag} frame={frame_id} source_sim={actual_t:.3f}s local={actual_t-t0:.3f}s',(8,28),cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),1,cv2.LINE_AA);put_image(cv2,screens/(tag+'_triptych.png'),panel);save(screens/(tag+'_metadata.json'),dict(public,stage_tag=tag,contact_evidence=truth['contact_state_gt'],visibility_state=v['visibility_state'],ground_truth_path=str((gt/'frames.jsonl').relative_to(root))))
  # Save naturally observed visibility contexts without changing camera/scene.
  tag=v['visibility_state']
  if tag in ['partial_occlusion','severe_occlusion','fully_occluded','out_of_fov_or_no_projection'] and not (screens/(tag+'_metadata.json')).exists():
   for kind,img in [('scene',scene_rgb[:,:,::-1]),('rgb',rgb[:,:,::-1]),('depth',preview)]:put_image(cv2,screens/(tag+'_'+kind+'.png'),img)
   save(screens/(tag+'_metadata.json'),dict(public,stage_tag=tag,contact_evidence=truth['contact_state_gt'],ground_truth_path=str((gt/'frames.jsonl').relative_to(root))))
  last_capture_t=actual_t;frame_costs.append(time.perf_counter()-begin);frame_id+=1
 try:
  c=contacts(mj,np,model,d,a.force_presence_tol);capture(c,['S0'],True,'P3R_INITIAL_OBSERVATION');next_regular=t0+1/a.fps
  for step in range(stepcount):
   next_command_index=step;require_active(root)
   if time.perf_counter()-start>a.trial_wall_limit_s:failure={'type':'wall_budget_exceeded','step':step};break
   if step<len(bank['ctrl']):ctrl=bank['ctrl'][step];source_phase=str(bank['source_phases'][step]);source_line=int(bank['source_line_ids'][step]);input_source_time=float(bank['source_times'][step])
   else:ctrl=bank['ctrl'][-1];source_phase='P3R_FIXED_FINAL_HOLD';source_line=None;input_source_time=None
   if not np.isfinite(ctrl).all() or np.any(ctrl<model.actuator_ctrlrange[:,0]-1e-12) or np.any(ctrl>model.actuator_ctrlrange[:,1]+1e-12):failure={'type':'input_control_outside_original_limits','step':step};break
   d.ctrl[:]=ctrl;mj.mj_step(model,d);physics_steps+=1;next_command_index=step+1
   # Forward only recomputes instantaneous derived quantities. Preserve warmstart;
   # never restore qpos/qvel/time, so rendering/events cannot prescribe dynamics.
   warm=d.qacc_warmstart.copy();mj.mj_forward(model,d);d.qacc_warmstart[:]=warm;forward_calls+=1
   c=contacts(mj,np,model,d,a.force_presence_tol);warnings=[int(w.number)-n for w,n in zip(d.warning,warning0)];q=d.qpos[:8];low=model.jnt_range[:8,0];high=model.jnt_range[:8,1]
   if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():failure={'type':'nonfinite_physics','step':step}
   elif any(warnings):failure={'type':'numerical_warning','step':step,'warning_count_deltas':warnings}
   elif np.any(q<low-1e-6) or np.any(q>high+1e-6):failure={'type':'joint_range_violation_beyond_1e-6_SI_numerical_tolerance','step':step}
   elif c['unexpected_robot_contacts']:failure={'type':'unexpected_robot_collision','step':step,'contacts':c['unexpected_robot_contacts']}
   reasons=tracker.update(float(d.time),source_phase,c,float(q[7]-q[6]),float(ctrl[7]-ctrl[6]));regular=float(d.time)+1e-10>=next_regular
   if regular:
    while next_regular<=float(d.time)+1e-10:next_regular+=1/a.fps
   append(stepf,dict(step=physics_steps,timestamp_sim=float(d.time),timestamp_sim_local=float(d.time)-t0,source_line=source_line,input_source_time=input_source_time,source_phase=source_phase,phase=tracker.phase,qpos=d.qpos.tolist(),qvel=d.qvel.tolist(),ctrl=d.ctrl.tolist(),gripper_opening_m=float(q[7]-q[6]),contact_state_gt=c,warning_count_deltas=warnings))
   if failure:reasons.append('failure')
   if regular or reasons:capture(c,reasons,regular,source_phase)
   if failure:break
  if last_capture_t is None or abs(last_capture_t-float(d.time))>1e-9:capture(c,['final']+(['failure'] if failure else []),False,source_phase)
 except CooperativePause as ex:
  paused_reason=str(ex)
 finally:
  renderer.close();videos.close();obsf.close();gtf.close();stepf.close()
 save(processed/'metrics.json',rows);save(gt/'frames.json',gtrows)
 with (processed/'metrics.csv').open('x',newline='') as f:
  fields=['frame_id','timestamp_sim','timestamp_sim_local','phase','source_phase','regular_sample','gripper_opening_m','projected_pixels','visible_pixels','object_visibility_gt','visibility_state','valid_depth_ratio','target_touches_image_border','target_in_front'];w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(rows)
 stages=tracker.summary();status='PAUSED_BY_USER' if paused_reason else 'DYNAMIC_S0_TO_S4_COMPLETED' if not failure and stages['S4_pass'] else 'RECORDED_FAILURE_OR_INCOMPLETE_STAGE_CHAIN'
 if paused_reason:
  checkpoint=np.empty(mj.mj_stateSize(model,spec),np.float64);mj.mj_getState(model,d,checkpoint,spec);checkpoint_path=root/'checkpoints'/(trial+'_physical_state_pause.npz');np.savez_compressed(checkpoint_path,state=checkpoint,state_spec=np.int64(spec),next_command_index=np.int64(next_command_index),physics_steps=np.int64(physics_steps),initial_source_time=np.float64(t0));save(checkpoint_path.with_suffix('.json'),dict(reason=paused_reason,state_path=str(checkpoint_path.relative_to(root)),state_sha256=sha(checkpoint_path),model_path=str(modelpath.relative_to(root)),model_sha256=sha(modelpath),source_input_sha256=meta['inputs_sha256'],next_command_index=next_command_index,physics_steps=physics_steps,current_sim_time=float(d.time),last_captured_frame_id=frame_id-1,automatic_resume=False))
 quality=dict(trial_id=trial,status=status,**stages,numerical_or_guard_failure=failure,paused_reason=paused_reason,paused_by_user=bool(paused_reason),next_command_index=next_command_index,new_physics_steps=physics_steps,physics_step_count_expected=stepcount,initial_state_restore_calls=1,qpos_or_qvel_prescription_calls_during_stepping=0,forward_calls_preserving_solver_warmstart=forward_calls,regular_frames=regular_count,event_and_final_extra_frames=frame_id-regular_count,all_frames=frame_id,wall_seconds=time.perf_counter()-start,cpu_seconds=time.process_time()-cpu,peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,frame_render_save_wall_seconds=frame_costs,model_parameters_tuned=False,automatic_retries=0,reference_final_state_agreement_not_required_for_new_physics=True)
 save(processed/'quality_report.json',quality)
 return dict(trial_id=trial,run_id=run_id,object_id=obj['object_id'],object_provenance=audit,seed=a.seed,model_id=sha(modelpath),model_path=str(modelpath.relative_to(root)),config_path=str(configpath.relative_to(root)),source_commit=source_commit,raw_dir=str(raw.relative_to(root)),processed_dir=str(processed.relative_to(root)),ground_truth_dir=str(gt.relative_to(root)),gt_dir=str(gt.relative_to(root)),physics_path=str((physics/'steps.jsonl').relative_to(root)),physics_dir=str(physics.relative_to(root)),video_dir=str((root/'videos'/trial).relative_to(root)),screenshots_dir=str(screens.relative_to(root)),videos_dir=str((root/'videos'/trial).relative_to(root)),camera_config=K,result=status,quality_report=quality)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--study-root',type=Path,required=True);p.add_argument('--fps',type=float,default=15.);p.add_argument('--hold-s',type=float,default=1.);p.add_argument('--hold-minimum-s',type=float,default=.5);p.add_argument('--force-presence-tol',type=float,default=1e-6);p.add_argument('--trial-wall-limit-s',type=float,default=600.);p.add_argument('--seed',type=int,default=17);p.add_argument('--max-trials',type=int,default=3);a=p.parse_args()
 if not 1<=a.max_trials<=3 or a.fps!=15. or not 0<=a.hold_s<=1. or not 0<a.hold_minimum_s<=a.hold_s or not 0<a.force_presence_tol<=.001:p.error('finite P3-R budget / declared cadence required')
 root=a.study_root.resolve(strict=True)
 import signal
 signal.signal(signal.SIGINT,signal_pause_handler);signal.signal(signal.SIGTERM,signal_pause_handler)
 sys.path.insert(0,str(root/'project/scripts'));from storage_guard import verify
 verify(root)
 if (root/'experiment_manifest.json').exists():raise RuntimeError('existing P3-R manifest; refuse overwrite or implicit rerun')
 log=root/'logs/dynamic_runtime';log.mkdir(parents=True,exist_ok=False);os.chdir(log)
 binding=json.loads((root/'parent_binding.json').read_text());parent=Path(binding['parent_root']);runtime=binding['pinned_runtime_paths'];os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',LIBGL_ALWAYS_SOFTWARE='1',LP_NUM_THREADS='2');sys.path[:0]=[runtime['pyopengl'],runtime['mujoco']]
 import mujoco as mj
 import numpy as np
 import cv2
 if mj.__version__!='3.2.3':raise ValueError('pinned MuJoCo version required')
 scene=root/'project/simulation/reference_scene';assert sha(scene/'model.xml')==PIN
 old_manifest=json.loads((scene/'manifest.json').read_text())
 for name,h in old_manifest['files'].items():assert sha(scene/name)==h
 meta=json.loads((root/'inputs/dynamic_controls/input_manifest.json').read_text());inputs=root/meta['inputs_path'];assert sha(inputs)==meta['inputs_sha256'] and meta['source_model_sha256']==PIN
 with np.load(inputs,allow_pickle=False) as z:bank={k:z[k].copy() for k in z.files}
 assert len(bank['ctrl'])==meta['actuator_steps'] and 0<len(bank['ctrl'])<=12000 and float(bank['source_times'][-1]-bank['initial_state'][0])<=24.;source_commit=subprocess_commit(root);run_id='P3R_dynamic_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:8];started=time.perf_counter();trials=[]
 save(root/'logs/dynamic_start.json',dict(run_id=run_id,created_at=now(),pid=os.getpid(),source_commit=source_commit,source_script_sha256=sha(__file__),objects=OBJECTS[:a.max_trials],formal_E01_started=False,hardware_connected=False))
 for obj in OBJECTS[:a.max_trials]:
  if pause_reason(root):break
  verify(root);trial=run_trial(a,root,mj,np,cv2,scene,bank,meta,obj,run_id,source_commit);trials.append(trial);save(root/'checkpoints'/(trial['object_id']+'_dynamic_complete.json'),trial)
  print(json.dumps({'trial_id':trial['trial_id'],'result':trial['result'],'physics_steps':trial['quality_report']['new_physics_steps'],'frames':trial['quality_report']['all_frames']},ensure_ascii=False),flush=True)
  if trial['quality_report']['numerical_or_guard_failure'] or trial['quality_report']['paused_by_user']:break
 files={str(p.relative_to(root)):sha(p) for folder in ['datasets','screenshots','videos','project/configs','project/simulation/derived_models','inputs'] for p in (root/folder).rglob('*') if p.is_file()}
 paused=bool(pause_reason(root) or any(t['quality_report']['paused_by_user'] for t in trials))
 result=dict(schema=1,run_id=run_id,status='PAUSED_BY_USER' if paused else 'BOUNDED_DYNAMIC_BATCH_COMPLETED',created_at=now(),scope='P3-R true dynamics from one recorded pregrasp initialization and finite historical actuator commands; no production closed-loop/new model inference claimed',source_commit=source_commit,script_sha256=sha(__file__),trials=trials,files=files,new_physics_steps=sum(t['quality_report']['new_physics_steps'] for t in trials),initial_state_restores=len(trials),state_prescriptions_during_stepping=0,hardware_connected=False,formal_E01_started=False,full_P3_accepted=False,wall_seconds=time.perf_counter()-started,inputs_manifest='inputs/dynamic_controls/input_manifest.json',old_manifests_modified=False)
 save(root/'experiment_manifest.json',result);print(json.dumps({'run_id':run_id,'status':result['status'],'trials':len(trials),'new_physics_steps':result['new_physics_steps'],'wall_seconds':result['wall_seconds']},ensure_ascii=False),flush=True)
 if paused:raise SystemExit(75)

def subprocess_commit(root):
 import subprocess
 p=subprocess.run(['git','-C',str(root),'rev-parse','HEAD'],capture_output=True,text=True,env=dict(os.environ,GIT_OPTIONAL_LOCKS='0'))
 return p.stdout.strip() if p.returncode==0 else 'uncommitted_new_version_source_sha256_bound'
if __name__=='__main__':main()
