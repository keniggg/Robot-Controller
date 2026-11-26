"""Three-object bounded A-model rendering replay; no new grasp or mj_step task."""
import argparse,csv,datetime,hashlib,json,math,os,resource,sys,time,uuid
from pathlib import Path
import xml.etree.ElementTree as ET
PIN='2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea'
CAM=dict(width=653,height=489,fx=395.7682800292969,fy=395.6027526855469,cx=324.9961242675781,cy=250.833984375,depth_unit='m',depth_dtype='float32')
OBJECTS=[dict(object_id='A_long_box',primitive='box',dimensions_m=[.04,.03,.0125],reference=True),dict(object_id='A_small_box',primitive='box',dimensions_m=[.015,.012,.0125],reference=False),dict(object_id='A_cylinder',primitive='cylinder',dimensions_m=[.02,.02,.0125],reference=False)]
STAGES=('initial','approach','first_contact','partial_occlusion','severe_occlusion','fully_occluded','final')
def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for x in iter(lambda:f.read(1048576),b''):h.update(x)
 return h.hexdigest()
def save(path,value):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
 with path.open('w') as f:json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False)
def now():return datetime.datetime.now(datetime.timezone.utc).isoformat()
def check_pin(actual):
 if actual!=PIN:raise ValueError('unsupported model: pinned A model required')
def initialize(a):
 root=a.root.resolve(strict=True)
 if not str(root).startswith('/home/zhuyupei/ssd_data/大论文/'):raise RuntimeError('outputs must be within requested SSD thesis folder')
 sys.path.insert(0,str(root/'project/scripts'))
 from storage_guard import verify as verify_storage
 verify_storage(root)
 if os.stat(root).st_dev!=os.stat('/home/zhuyupei/ssd_data').st_dev:raise RuntimeError('SSD device differs')
 if os.statvfs(root).f_bavail*os.statvfs(root).f_frsize<1024**3:raise RuntimeError('less than 1GiB free; no fallback')
 (root/'logs/E01').mkdir(parents=True,exist_ok=True)
 os.chdir(root/'logs/E01')  # MuJoCo C warnings must remain on the bound SSD.
 os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',LIBGL_ALWAYS_SOFTWARE='1',LP_NUM_THREADS='2')
 sys.path[:0]=[str(root/'project/vendor/pyopengl_3_1_7'),str(root/'project/vendor/mujoco-3.2.3')]
 import mujoco as mj
 import numpy as np
 import cv2
 from visibility import evaluate_visibility,observation_record
 from functools import partial
 evaluate_visibility=partial(evaluate_visibility,far_m=a.valid_depth_max_m)
 if mj.__version__!='3.2.3':raise ValueError('MuJoCo 3.2.3 required')
 scene=root/'project/simulation/reference_scene';m=json.loads((scene/'manifest.json').read_text());check_pin(m['model_sha256']);check_pin(sha(scene/'model.xml'))
 for n,h in m['files'].items():
  if sha(scene/n)!=h:raise ValueError('reference asset differs: '+n)
 frozen=json.loads((root/'project/simulation/replay_states.json').read_text());check_pin(frozen['source_model_sha256'])
 for x in frozen['states']:check_pin(x['record']['model_sha256'])
 return root,mj,np,cv2,scene,m,frozen,evaluate_visibility,observation_record

def restore(mj,np,m,d,state,spec):
 v=np.asarray(state,np.float64)
 if v.shape!=(mj.mj_stateSize(m,spec),) or not np.isfinite(v).all():raise ValueError('finite exact-size state required')
 mj.mj_setState(m,d,v,spec);mj.mj_forward(m,d);mj.mj_setState(m,d,v,spec)
 b=np.empty_like(v);mj.mj_getState(m,d,b,spec)
 if b.tobytes()!=v.tobytes():raise ValueError('render state changed')

def renderers(mj,m):
 # Enlarged offscreen capacity affects display only; source RGB stays653x489.
 m.vis.global_.offwidth=1280;m.vis.global_.offheight=960
 r=mj.Renderer(m,489,653);old=int(m.vis.quality.offsamples)
 try:
  m.vis.quality.offsamples=0;d=mj.Renderer(m,489,653)
 finally:m.vis.quality.offsamples=old
 if int(d._mjr_context.offSamples)!=0:raise ValueError('single sample depth required')
 g=mj.Renderer(m,960,1280)
 return r,d,g

def render(mj,np,m,d,r,z,g):
 r.update_scene(d,camera='unknown_rgbd');rgb=r.render().copy()
 z.update_scene(d,camera='unknown_rgbd');z.enable_depth_rendering()
 try:depth=z.render().copy().astype(np.float32)
 finally:z.disable_depth_rendering()
 z.enable_segmentation_rendering()
 try:seg=z.render().copy()
 finally:z.disable_segmentation_rendering()
 gid=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'target_obb');vis=(seg[:,:,0]==gid)&(seg[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM));old=int(m.geom_group[gid])
 if np.any((m.geom_group==5)&(np.arange(m.ngeom)!=gid)):raise ValueError('target projection group occupied')
 try:
  m.geom_group[gid]=5;o=mj.MjvOption();o.geomgroup[:]=0;o.geomgroup[5]=1
  z.update_scene(d,camera='unknown_rgbd',scene_option=o);z.enable_segmentation_rendering()
  try:only=z.render().copy()
  finally:z.disable_segmentation_rendering()
 finally:m.geom_group[gid]=old
 proj=(only[:,:,0]==gid)&(only[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM))
 c=mj.MjvCamera();c.type=mj.mjtCamera.mjCAMERA_FREE;c.lookat[:]=[.18,0,.17];c.distance=.9;c.azimuth=135;c.elevation=-25
 g.update_scene(d,camera=c);global_rgb=g.render().copy()
 return rgb,depth,vis,proj,global_rgb

def ray_check(mj,np,m,d,depth):
 cid=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd');R=d.cam_xmat[cid].reshape(3,3);p=d.cam_xpos[cid].copy();near=float(m.vis.map.znear*m.stat.extent);err=[];gid=np.empty(1,np.int32)
 for v in range(30,459,70):
  for u in range(30,623,90):
   q=R@np.array([(u-CAM['cx'])/CAM['fx'],-(v-CAM['cy'])/CAM['fy'],-1.]);n=float(np.linalg.norm(q));q/=n;offset=near*n
   distance=mj.mj_ray(m,d,p+q*offset,q,None,1,-1,gid)
   if distance>0 and 0<depth[v,u]<2:err.append(abs(float(depth[v,u])-(distance+offset)/n))
 return dict(samples=len(err),p95_error_m=float(np.percentile(err,95)) if err else None,max_error_m=max(err) if err else None,passed=bool(err and np.percentile(err,95)<.001),scope='numerical ray/render consistency, not D405 measurement accuracy')

def verify(a,c):
 root,mj,np,cv2,scene,meta,frozen,metric,_=c;s=time.perf_counter();cpu=time.process_time()
 m=mj.MjModel.from_xml_path(str(scene/'model.xml'));d=mj.MjData(m);restore(mj,np,m,d,frozen['states'][0]['record']['state'],meta['state_spec']);r,z,global_renderer=renderers(mj,m)
 try:
  rgb,depth,v,p,global_rgb=render(mj,np,m,d,r,z,global_renderer);projection=ray_check(mj,np,m,d,depth);values=metric(p,v,depth)
  indices={0,len(frozen['states'])//2,len(frozen['states'])-1}
  for j,item in enumerate(frozen['states']):
   if item['record'].get('phase')=='APPROACH_TARGET':indices.add(j);break
  for j,item in enumerate(frozen['states']):
   if 'first_recorded_target_finger_contact' in item['selection_reason']:indices.add(j)
  views=[]
  for k,j in enumerate(sorted(indices)):
   item=frozen['states'][j];rec=item['record'];restore(mj,np,m,d,rec['state'],meta['state_spec']);rgb,depth,v,p,gimg=render(mj,np,m,d,r,z,global_renderer);prefix=root/'screenshots/P2'/f'view_{k:02d}';dp=preview(cv2,np,depth)
   for name,img in [('scene',gimg[:,:,::-1]),('rgb',rgb[:,:,::-1]),('depth',dp)]:imgwrite(cv2,Path(str(prefix)+'_'+name+'.png'),img)
   row=dict(frame_id=k,timestamp_sim=float(rec['state'][0]),simulation_phase=rec.get('phase','unknown'),object_id='A_long_box')
   panels=[cv2.resize(img,(800,600),interpolation=cv2.INTER_AREA) for img in [gimg[:,:,::-1],rgb[:,:,::-1],dp]];combo=np.hstack(panels)
   label=f'P2 REPLAY frame={k} sim={row["timestamp_sim"]:.3f}s phase={row["simulation_phase"]} object=A_long_box camera=unknown_rgbd'
   cv2.rectangle(combo,(0,0),(2400,40),(0,0,0),-1);cv2.putText(combo,label,(8,26),cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),1,cv2.LINE_AA);imgwrite(cv2,Path(str(prefix)+'_triptych.png'),combo)
   body=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'diagnostic_target');cid=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd');gtpath=root/'datasets/ground_truth/P2'/f'view_{k:02d}.npz';gtpath.parent.mkdir(parents=True,exist_ok=True);np.savez_compressed(gtpath,target_projected_mask=p,target_visible_mask=v,depth_gt_m=depth)
   view=dict(row,camera_id='unknown_rgbd',trial_id='P2_frozen_reference_views',timestamp_wall=now(),source_line=item['source_line'],source_line_sha256=item['source_line_sha256'],target_in_front=bool((d.cam_xmat[cid].reshape(3,3).T@(d.xpos[body]-d.cam_xpos[cid]))[2]<0),target_in_front_basis='target center in OpenGL camera negative z',camera_target_distance_m=float(np.linalg.norm(d.xpos[body]-d.cam_xpos[cid])),camera_position_world_m=d.cam_xpos[cid].tolist(),target_position_world_m=d.xpos[body].tolist(),gripper_position_world_m=d.xpos[mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'Link6')].tolist(),new_physics_steps=0,raw_rgb_resolution=[653,489],global_resolution=[1280,960],ground_truth_path=str(gtpath.relative_to(root)),**metric(p,v,depth));save(Path(str(prefix)+'_metadata.json'),view);views.append(view)
 finally:r.close();z.close();global_renderer.close()
 result=dict(schema=1,kind='P2_ideal_A_geometry_component',created_at=now(),source_model_sha256=PIN,camera=CAM,views=views,projection_check=projection,visibility_contract=values,new_render_physics_steps=0,hardware_connected=False,real_camera_revalidated=False,ideal_optical_window_assumption=True,passed=projection['passed'] and depth.dtype==np.float32,wall_sec=time.perf_counter()-s,cpu_sec=time.process_time()-cpu,maxrss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
 if a.dynamics_probe_steps:
  probe=mj.MjData(m);restore(mj,np,m,probe,frozen['states'][0]['record']['state'],meta['state_spec']);before=[int(w.number) for w in probe.warning];start=float(probe.time);t=time.perf_counter()
  for _ in range(a.dynamics_probe_steps):mj.mj_step(m,probe)
  warnings=[int(w.number)-x for w,x in zip(probe.warning,before)]
  result['numerical_probe']=dict(real_mj_steps=a.dynamics_probe_steps,initial_sim_time=start,final_sim_time=float(probe.time),finite=bool(np.isfinite(probe.qpos).all() and np.isfinite(probe.qvel).all()),warning_count_deltas=warnings,wall_sec=time.perf_counter()-t,grasp_executed=False,qpos_prescribed_during_stepping=False,scope='short numerical component, not new task/contact acceptance',passed=not any(warnings) and bool(np.isfinite(probe.qpos).all() and np.isfinite(probe.qvel).all()) and abs(float(probe.time)-start-a.dynamics_probe_steps*float(m.opt.timestep))<1e-9)
  result['passed']=bool(result['passed'] and result['numerical_probe']['passed'])
 save(root/'reports/P2_adapter_geometry_verification.json',result)
 return result

def select_states(states,n):
 wanted={0,len(states)-1}
 for phase in ['APPROACH_TARGET','COMPLIANT_CLOSE','MOVE_PREGRASP']:
  for i,x in enumerate(states):
   if x['record'].get('phase')==phase:wanted.add(i);break
 for i,x in enumerate(states):
  if 'first_recorded_target_finger_contact' in x['selection_reason']:wanted.add(i)
 for j in range(2*n):
  if len(wanted)>=min(n,len(states)):break
  wanted.add(round(j*(len(states)-1)/max(1,2*n-1)))
 return [states[i] for i in sorted(wanted)]

def derive(scene,path,obj):
 tree=ET.fromstring((scene/'model.xml').read_text());target=tree.find(".//body[@name='diagnostic_target']");geom=target.find("geom[@name='target_obb']")
 if not obj['reference']:
  x,y,z=obj['dimensions_m'];reference_size=[float(v) for v in geom.get('size').split()];reference_mass=float(target.find('inertial').get('mass'));density=reference_mass/(8*math.prod(reference_size));mass=density*x*y*z
  if obj['primitive']=='box':
   geom.set('type','box');geom.set('size',f'{x/2} {y/2} {z/2}');inertia=[mass*(y*y+z*z)/12,mass*(x*x+z*z)/12,mass*(x*x+y*y)/12]
  else:
   mass=density*math.pi*(x/2)**2*z;geom.set('type','cylinder');geom.set('size',f'{x/2} {z/2}');inertia=[mass*(3*(x/2)**2+z*z)/12]*2+[mass*(x/2)**2/2]
  inertial=target.find('inertial');inertial.set('mass',str(mass));inertial.set('diaginertia',' '.join(map(str,inertia)))
 tree.find('compiler').set('meshdir',str((scene/'assets').resolve()));path.parent.mkdir(parents=True,exist_ok=True);path.write_text(ET.tostring(tree,encoding='unicode'))
 return dict(object=obj,source_model_sha256=PIN,derived_model_sha256=sha(path),modifications=['meshdir relocation inside independent project']+([] if obj['reference'] else ['target primitive dimensions/type/mass/inertia']),geometry_provenance='known synthetic primitive; not measured real-object twin',counterfactual_geometry=not obj['reference'],dynamics_validated_for_derived_object=False,new_mj_step_calls=0,vertical_extent_policy='all three objects use source reference height12.5mm; replay source center/z/yaw unchanged',comparison_scope='lateral_dimensions_and_shape_only',height_choice_reason='avoid added floating/support-penetration confound when reusing recorded object center; not a new contact simulation')

def preview(cv2,np,d):
 valid=np.isfinite(d)&(d>0)&(d<2);a=np.clip(d/.6*255,0,255).astype(np.uint8);a=cv2.applyColorMap(a,cv2.COLORMAP_TURBO);a[~valid]=0;return a

def imgwrite(cv2,path,img):
 path.parent.mkdir(parents=True,exist_ok=True)
 if not cv2.imwrite(str(path),img):raise IOError('image write failed '+str(path))
def annotation(cv2,img,row,trial):
 img=cv2.resize(img,None,fx=2,fy=2,interpolation=cv2.INTER_NEAREST);cv2.rectangle(img,(0,0),(img.shape[1],55),(0,0,0),-1)
 label=f"REPLAY frame={row['frame_id']} sim={row['timestamp_sim']:.3f}s phase={row['simulation_phase']}"
 cv2.putText(img,label,(8,22),cv2.FONT_HERSHEY_SIMPLEX,.48,(255,255,255),1,cv2.LINE_AA)
 cv2.putText(img,f"trial={trial} object={row['object_id']} camera=unknown_rgbd",(8,44),cv2.FONT_HERSHEY_SIMPLEX,.37,(255,255,255),1,cv2.LINE_AA);return img

def videos(cv2,np,frames,out,times):
 out.mkdir(parents=True,exist_ok=True);writers={};counts={}
 try:
  for i in range(len(times)):
   prefix=frames/f'{i:03d}';rgb=cv2.imread(str(prefix)+'_rgb.png');g=cv2.imread(str(prefix)+'_scene.png');d=cv2.imread(str(prefix)+'_depth_preview.png');deg=cv2.imread(str(prefix)+'_degraded_depth_preview.png')
   for name,img in dict(scene=g,wrist=rgb,rgbd=np.hstack([rgb,d]),degradation=np.hstack([d,deg])).items():
    img=cv2.copyMakeBorder(img,0,img.shape[0]%2,0,img.shape[1]%2,cv2.BORDER_CONSTANT,value=0)
    if name not in writers:
     w=cv2.VideoWriter(str(out/(name+'.mp4')),cv2.VideoWriter_fourcc(*'mp4v'),4.,(img.shape[1],img.shape[0]))
     if not w.isOpened():raise RuntimeError('video writer unavailable')
     writers[name]=w;counts[name]=0
    writers[name].write(img);counts[name]+=1
 finally:
  for w in writers.values():w.release()
 save(out/'video_manifest.json',dict(encoded_fps=4.,frames=counts,source_sim_times_sec=times,time_mapping='sparse recorded-state slideshow; explicit simulation timestamp per encoded frame',acquisition_fps_claimed=False,right_bottom_padding_to_even=True))


def pilot(a,c,verification):
 root,mj,np,cv2,scene,meta,frozen,metric,observation=c
 gates=json.loads((a.gates or root/'reports/stage_gates.json').read_text())
 if any(gates.get(k)!='PASS' for k in ['P0','P1','P2']):raise RuntimeError('P0/P1/P2 PASS required')
 if not verification['passed']:raise RuntimeError('P2 geometry verification failed')
 if (root/'experiment_manifest.json').exists():raise RuntimeError('existing pilot; refuse implicit overwrite/rerun')
 started=time.perf_counter();cpu=time.process_time();run='E01_pilot_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:8];states=select_states(frozen['states'],a.max_frames);trials=[]
 for oi,obj in enumerate(OBJECTS):
  from storage_guard import verify as verify_storage
  verify_storage(root)
  trial=run+'_'+obj['object_id'];dirs={k:root/'datasets'/k/'E01'/trial for k in ['raw','processed','ground_truth','annotations']}
  for p in dirs.values():p.mkdir(parents=True,exist_ok=False)
  frames=dirs['raw']/'frames';frames.mkdir();gtframes=dirs['ground_truth']/'frames';gtframes.mkdir();screens=root/'screenshots/E01'/trial;screens.mkdir(parents=True)
  config_path=root/'project/configs'/(obj['object_id']+'_pilot.json');config=dict(schema=1,run_id=run,trial_id=trial,object=obj,seed=a.seed,scope='recorded-state rendering replay; no new physical task',max_frames=a.max_frames,valid_depth_evaluation=dict(min_m=0.,max_m=a.valid_depth_max_m,endpoints='strict',source='software evaluation window; historical virtual_rgbd uses 2m, not hardware range'),depth_preview_color_range_m=[0.,.6],degradation=dict(kind='independent_pixel_dropout_sensitivity',dropout_probability=a.dropout_probability,empirical_D405_calibration=False,parameter_source='explicit sensitivity assumption'),visibility_thresholds=dict(severe_below=.25,partial_below=.95,source='engineering bin assumption'));save(config_path,config)
  modelpath=root/'project/simulation/derived_models'/(obj['object_id']+'.xml');derivation=derive(scene,modelpath,obj);save(modelpath.with_suffix('.json'),derivation)
  m=mj.MjModel.from_xml_path(str(modelpath));d=mj.MjData(m);r,z,global_renderer=renderers(mj,m);rows=[];truth=[];stages={};frame_costs=[]
  try:
   for i,item in enumerate(states):
    verify_storage(root)
    began=time.perf_counter();rec=item['record'];restore(mj,np,m,d,rec['state'],meta['state_spec']);rgb,depth,visible,projected,global_rgb=render(mj,np,m,d,r,z,global_renderer);values=metric(projected,visible,depth)
    rng=np.random.default_rng(np.random.SeedSequence([a.seed,oi,i]));degraded=depth.copy();drop=(rng.random(depth.shape)<config['degradation']['dropout_probability'])&np.isfinite(depth)&(depth>0)&(depth<config['valid_depth_evaluation']['max_m']);degraded[drop]=0;degmetric=metric(projected,visible,degraded)
    prefix=frames/f'{i:03d}';rgbpath=Path(str(prefix)+'_rgb.png');depthpath=Path(str(prefix)+'_depth.npy');imgwrite(cv2,rgbpath,rgb[:,:,::-1]);np.save(depthpath,depth,allow_pickle=False);imgwrite(cv2,Path(str(prefix)+'_scene.png'),global_rgb[:,:,::-1]);dp=preview(cv2,np,depth);degp=preview(cv2,np,degraded);imgwrite(cv2,Path(str(prefix)+'_depth_preview.png'),dp);imgwrite(cv2,Path(str(prefix)+'_degraded_depth_preview.png'),degp);np.save(dirs['processed']/f'{i:03d}_degraded_depth.npy',degraded,allow_pickle=False)
    public=observation(str(rgbpath.relative_to(root)),str(depthpath.relative_to(root)),CAM,float(rec['state'][0]),now());public.update(run_id=run,trial_id=trial,object_id=obj['object_id'],scene_id=obj['object_id']+'_recorded_state_replay',model_id=sha(modelpath),camera_id='unknown_rgbd',frame_id=i,seed=a.seed,robot_joint_state=d.qpos[:8].tolist(),gripper_opening=float(d.qpos[7]-d.qpos[6]),gripper_command=d.ctrl[-2:].tolist(),simulation_phase=rec.get('phase','unknown'),valid_depth_ratio_full_frame=float(((depth>0)&(depth<config['valid_depth_evaluation']['max_m'])&np.isfinite(depth)).mean()));save(dirs['raw']/f'{i:03d}_observation.json',public)
    body=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'diagnostic_target');palm=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'Link6');finger=obj['reference'] and any(x.get('target_finger') for x in rec.get('measurement',{}).get('contact_pairs',[]));contact='recorded_finger_contact' if finger else 'recorded_no_finger_contact' if obj['reference'] else None
    gt=dict(frame_id=i,timestamp_sim=public['timestamp_sim'],object_pose_gt=dict(frame_id='world/base_link',position=d.xpos[body].tolist(),rotation=d.xmat[body].reshape(3,3).tolist()),gripper_pose_gt=dict(frame_id='Link6_in_world/base_link',position=d.xpos[palm].tolist(),rotation=d.xmat[palm].reshape(3,3).tolist()),contact_state_gt=contact,contact_provenance='historical_MuJoCo_numerical_contact_not_real_skin_force' if obj['reference'] else 'unavailable_counterfactual_geometry',source_path=frozen['source_path'],source_line=item['source_line'],source_line_sha256=item['source_line_sha256'],source_timestamp_wall_utc_ns=rec.get('producer_utc_ns'),source_real_mj_step_count=rec.get('real_mj_step_calls'),ideal_target_mask_is_yolo_prediction=False,**values);truth.append(gt);np.savez_compressed(gtframes/f'{i:03d}.npz',target_projected_mask=projected,target_visible_mask=visible,depth_gt_m=depth)
    row=dict(public,**values,target_in_front=bool((d.cam_xmat[mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')].reshape(3,3).T@(d.xpos[body]-d.cam_xpos[mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')]))[2]<0),target_in_front_basis='target center in OpenGL camera negative z',camera_target_distance_m=float(np.linalg.norm(d.xpos[body]-d.cam_xpos[mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'unknown_rgbd')])),pose_error_m=None,contact_state_gt=contact,ideal_valid_depth_ratio=values['valid_depth_ratio'],degraded_valid_depth_ratio=degmetric['valid_depth_ratio'],degradation_source='sensitivity_assumption',degraded_depth_path=str((dirs['processed']/f'{i:03d}_degraded_depth.npy').relative_to(root)));rows.append(row)
    available=[]
    if i==0:available.append('initial')
    if rec.get('phase')=='APPROACH_TARGET':available.append('approach')
    if obj['reference'] and 'first_recorded_target_finger_contact' in item['selection_reason']:available.append('first_contact')
    if values['visibility_state'] in ['partial_occlusion','severe_occlusion','fully_occluded']:available.append(values['visibility_state'])
    if i==len(states)-1:available.append('final')
    for stage in available:
     if stage in stages:continue
     stages[stage]=dict(frame_id=i,timestamp_sim=row['timestamp_sim'],simulation_phase=row['simulation_phase'])
     for name,img in [('scene',global_rgb[:,:,::-1]),('rgb',rgb[:,:,::-1]),('depth',dp)]:
      imgwrite(cv2,screens/(stage+'_'+name+'_original.png'),img)
      imgwrite(cv2,screens/(stage+'_'+name+'.png'),annotation(cv2,img,row,trial))
     panels=[cv2.resize(img,(800,600),interpolation=cv2.INTER_AREA) for img in [global_rgb[:,:,::-1],rgb[:,:,::-1],dp]]
     composite=np.hstack(panels)
     label=f'REPLAY trial={trial} frame={i} sim={row["timestamp_sim"]:.3f}s phase={row["simulation_phase"]} obj={obj["object_id"]} cam=unknown_rgbd'
     cv2.rectangle(composite,(0,0),(2400,38),(0,0,0),-1);cv2.putText(composite,label,(10,25),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1,cv2.LINE_AA)
     imgwrite(cv2,screens/(stage+'_triptych.png'),composite)
     save(screens/(stage+'_metadata.json'),dict(trial_id=trial,frame_id=i,timestamp_sim=row['timestamp_sim'],timestamp_wall=row['timestamp_wall'],simulation_phase=row['simulation_phase'],object_id=obj['object_id'],camera_id='unknown_rgbd',source_line=item['source_line'],source_line_sha256=item['source_line_sha256'],source_rgb_resolution=[653,489],source_global_resolution=[1280,960],triptych_width=2400,kind='recorded_state_replay',new_mj_step=0))
    frame_costs.append(time.perf_counter()-began)
  finally:r.close();z.close();global_renderer.close()
  save(dirs['processed']/'metrics.json',rows);save(dirs['ground_truth']/'frames.json',truth)
  columns=['frame_id','timestamp_sim','simulation_phase','projected_pixels','visible_pixels','object_visibility_gt','occlusion_ratio','valid_depth_pixels','valid_depth_ratio','visibility_state','tracking_status','tracking_confidence','pose_error_m','frame_age_sim_sec','ideal_valid_depth_ratio','degraded_valid_depth_ratio']
  with (dirs['processed']/'metrics.csv').open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore');w.writeheader();w.writerows(rows)
  quality=dict(trial_id=trial,frames=len(rows),kind='render_replay_only',new_physics_steps=0,screenshot_stages={s:dict(status='observed',**stages[s]) if s in stages else dict(status='unobserved',reason='not present in selected recorded states; no staged fabrication') for s in STAGES},tracking='not_implemented',pose_estimation='not_implemented',counterfactual_geometry=not obj['reference'],new_dynamic_trial_validated=False,degradation_empirical_D405_calibration=False,frame_render_and_save_wall_sec=frame_costs);save(dirs['processed']/'quality_report.json',quality);videos(cv2,np,frames,root/'videos/E01'/trial,[x['timestamp_sim'] for x in rows])
  trials.append(dict(run_id=run,trial_id=trial,object_id=obj['object_id'],seed=a.seed,model_id=sha(modelpath),model_path=str(modelpath.relative_to(root)),camera_config=CAM,config_path=str(config_path.relative_to(root)),source_commit=a.source_commit,raw_dir=str(dirs['raw'].relative_to(root)),processed_dir=str(dirs['processed'].relative_to(root)),ground_truth_dir=str(dirs['ground_truth'].relative_to(root)),screenshots_dir=str(screens.relative_to(root)),frames=len(rows),result='measurement_chain_replay_complete; physical_trial_not_executed',quality_report=quality))
 files={str(f.relative_to(root)):sha(f) for base in ['datasets','screenshots','videos','project/configs','project/simulation/derived_models'] for f in (root/base).rglob('*') if f.is_file()}
 result=dict(schema=1,run_id=run,created_at=now(),scope='P3 rendering replay measurement chain; not new dynamics/grasp or formal E01',trials=trials,files=files,reference_model_sha256=PIN,frozen_states_sha256=sha(root/'project/simulation/replay_states.json'),source_trajectory_path=frozen['source_path'],source_trajectory_sha256=frozen['source_sha256'],new_physics_steps=0,hardware_connected=False,formal_E01_started=False,wall_sec=time.perf_counter()-started,cpu_sec=time.process_time()-cpu,maxrss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,affinity_cpus=len(os.sched_getaffinity(0)),renderer_threads=2)
 save(root/'experiment_manifest.json',result);save(root/'logs/E01/pilot_resource_and_result.json',result);print(json.dumps(dict(run_id=run,trials=3,frames_per_trial=len(states),wall_sec=result['wall_sec'],new_physics_steps=0)))

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);p.add_argument('--max-frames',type=int,default=18);p.add_argument('--seed',type=int,default=17);p.add_argument('--verify-only',action='store_true');p.add_argument('--dynamics-probe-steps',type=int,default=0);p.add_argument('--dropout-probability',type=float,default=.10);p.add_argument('--valid-depth-max-m',type=float,default=2.);p.add_argument('--gates',type=Path);p.add_argument('--source-commit',default='independent_project_uncommitted');a=p.parse_args()
 if not 6<=a.max_frames<=32:p.error('6..32 frames per each of three objects required')
 if not 0<=a.dynamics_probe_steps<=100:p.error('numerical probe bound 0..100')
 if not math.isfinite(a.dropout_probability) or not 0<=a.dropout_probability<=1:p.error('dropout probability must be finite in[0,1]')
 if not math.isfinite(a.valid_depth_max_m) or a.valid_depth_max_m<=0:p.error('software depth evaluation maximum must be finite positive')
 c=initialize(a);v=verify(a,c)
 if not a.verify_only:pilot(a,c,v)
if __name__=='__main__':main()
