"""P3-R saved-data figures. Reads completed artifacts; never starts physics or inference."""
import argparse
import csv
import datetime as dt
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import sys

plt=np=Image=mpl=None
PHASES=['S0','S1','S2','S3','S4']
TITLES={1:'P3-R scene: first saved state for each synthetic object',2:'Actually observed S0-S4 camera stages',3:'New dynamics: actual opening and simulated bilateral contact',4:'Visibility and image-field boundary status',5:'Depth validity: offline target and predicted-mask domains',6:'Actual predicted masks and hidden evaluation masks',7:'Actual segmentation IoU and pose-estimation scope',8:'Causal visual frame age and continuous loss',9:'A / B0 / B1 / C degradation evidence and applicability',10:'Actual phase coverage and incomplete outcomes'}
NAMES={1:'platform',2:'observed_stages',3:'dynamics_contact',4:'visibility_fov',5:'depth_quality',6:'predicted_masks',7:'segmentation_pose',8:'age_loss',9:'degradation_scope',10:'phase_coverage'}


def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for b in iter(lambda:f.read(1048576),b''):h.update(b)
 return h.hexdigest()


def read(p):return json.loads(Path(p).read_text())
def write(p,obj):
 p=Path(p);p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def finite(x):
 try:return x is not None and math.isfinite(float(x))
 except (ValueError,TypeError):return False

def pick(row,*keys,default=None):
 for key in keys:
  value=row
  for part in key.split('.'):
   if not isinstance(value,dict) or part not in value:value=None;break
   value=value[part]
  if value is not None:return value
 return default

def num(row,*keys):
 x=pick(row,*keys)
 return float(x) if finite(x) else float('nan')

def phase(row):return str(pick(row,'phase','stage','simulation_phase',default='UNKNOWN'))
def rows_from(p):
 p=Path(p)
 if p.suffix=='.jsonl':return [json.loads(s) for s in p.read_text().splitlines() if s.strip()]
 value=read(p)
 if isinstance(value,list):return value
 if isinstance(value,dict):
  for k in ['frames','metrics','records','packets','rows']:
   if isinstance(value.get(k),list):return value[k]
 raise ValueError('Expected a frame/metric list: '+str(p))

def check_storage(root,out):
 if root==out or root in out.parents:pass
 else:raise RuntimeError('Output must stay within this new P3-R root')
 if not (root/'parent_binding.json').is_file():raise RuntimeError('P3-R parent_binding.json missing; refusing parent/old root output')
 if not (root/'source_snapshot/parent_protected_baseline.json').is_file():raise RuntimeError('Old-parent protection baseline missing')
 binding=read(root/'storage_binding.json')
 if binding.get('backend')!='ssd' or Path(binding.get('root','')).resolve()!=root:raise RuntimeError('SSD binding root/backend mismatch')
 spec=importlib.util.spec_from_file_location('p3r_figure_storage_guard',root/'project/scripts/storage_guard.py');module=importlib.util.module_from_spec(spec);sys.dont_write_bytecode=True;spec.loader.exec_module(module);module.verify(root)
 cache=Path(os.environ.get('MPLCONFIGDIR',str(root/'logs/.mplcache'))).resolve()
 if root not in cache.parents:raise RuntimeError('MPLCONFIGDIR must stay inside new P3-R root')



def execution_gate(root,software_fixture=False):
 if software_fixture:return
 guard=Path(root)/'project/scripts/deadline_guard.py'
 if not guard.is_file():raise RuntimeError('Required deadline_guard.py missing')
 spec=importlib.util.spec_from_file_location('p3r_figure_deadline_guard',guard);module=importlib.util.module_from_spec(spec);sys.dont_write_bytecode=True;spec.loader.exec_module(module);module.check(Path(root))


def plotting(root):
 global plt,np,Image,mpl
 if plt is not None:return
 os.environ.setdefault('MPLCONFIGDIR',str(root/'logs/.mplcache'))
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as pyplot
 import numpy
 from PIL import Image as PILImage
 mpl,plt,np,Image=matplotlib,pyplot,numpy,PILImage
 plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,'figure.facecolor':'white','savefig.facecolor':'white','path.simplify':False})


class Context:
 def __init__(self,root):
  self.root=root;self.hashes={};self.expected={};self.manifests=[];self.optional_status={};self.used=set();self.loaded=[]
  self.exp=self.manifest(root/'experiment_manifest.json')
  for name in ['results/vision/manifest.json','results/vision_manifest.json','results/degradation/manifest.json','results/degradation_manifest.json','analysis_manifest.json']:
   p=root/name
   if p.is_file():self.manifest(p)
  trials=self.exp.get('trials')
  if not isinstance(trials,list) or not trials:raise ValueError('No trials in new experiment_manifest.json')
  for record in trials:self.load_trial(record)
  self.parent_baseline=root/'source_snapshot/parent_protected_baseline.json'
  self.parent_anchor_hashes={}
  if self.parent_baseline.exists():
   self.add(self.parent_baseline)
   for x in read(self.parent_baseline)['old_files']:
    p=Path(x['path']);actual=sha(p)
    if actual!=x['sha256']:raise ValueError('Old parent artifact changed: '+str(p))
    self.parent_anchor_hashes[str(p)]=actual
 def path(self,value):
  p=Path(value)
  return p.resolve() if p.is_absolute() else (self.root/p).resolve()
 def add(self,p,require_declared=False):
  p=Path(p).resolve()
  if not p.is_file():raise FileNotFoundError(str(p))
  self.used.add(str(p))
  if str(p) not in self.hashes:self.hashes[str(p)]=sha(p)
  if require_declared and str(p) not in self.expected:raise ValueError('Used artifact missing manifest SHA256: '+str(p))
  if str(p) in self.expected and self.hashes[str(p)]!=self.expected[str(p)]:raise ValueError('Input SHA256 mismatch: '+str(p))
  return p
 def manifest(self,p):
  p=self.add(p);j=read(p);self.manifests.append({'path':str(p),'sha256':sha(p)})
  files=j.get('files',{})
  external_inputs=j.get('input_files',{})
  if isinstance(external_inputs,dict):files=dict(files,**external_inputs)
  if isinstance(files,list):files={x['path']:x['sha256'] for x in files}
  if not isinstance(files,dict):raise ValueError('Manifest files must be a mapping: '+str(p))
  for name,value in files.items():
   expected=value if isinstance(value,str) else value.get('sha256')
   q=self.path(name)
   if str(q) in self.expected and self.expected[str(q)]!=expected:raise ValueError('Conflicting manifest hashes: '+str(q))
   self.expected[str(q)]=expected
  for name in files:self.add(self.path(name),require_declared=True)
  return j
 def load_trial(self,record):
  t=dict(record);tid=t['trial_id'];t['_raw']=self.path(t.get('raw_dir','datasets/raw/'+tid));t['_processed']=self.path(t.get('processed_dir','datasets/processed/'+tid));t['_gt']=self.path(t.get('ground_truth_dir',t.get('gt_dir','datasets/ground_truth/'+tid)))
  t['_metrics']=self.add(t['_processed']/'metrics.json',True);t['_rows']=rows_from(t['_metrics'])
  if not t['_rows']:raise ValueError('Empty trial metrics: '+tid)
  for row in t['_rows']:
   if not finite(pick(row,'timestamp_sim','timestamp_sim_local')):raise ValueError('Frame simulation time missing: '+tid)
  t['_t0']=float(pick(t['_rows'][0],'timestamp_sim',default=0))
  t['_observations']={};t['_truth']={}
  gt_index=t['_gt']/'frames.jsonl'
  if gt_index.exists():
   self.add(gt_index,True);t['_truth']={str(x['frame_id']):x for x in rows_from(gt_index)}
  obs=t['_raw']/'observations.jsonl'
  if obs.exists():
   self.add(obs,True);t['_observations']={str(x['frame_id']):x for x in rows_from(obs)}
  raw_files=[p for p in t['_raw'].rglob('*') if p.is_file()]
  if not raw_files:raise ValueError('Empty raw trial: '+tid)
  for p in raw_files:self.add(p,True)
  t['_degradation']=[];t['_degradation_path']=None
  dp=self.root/'results/degradation'/tid/'metrics.json'
  if dp.exists():t['_degradation_path']=self.add(dp,True);t['_degradation']=rows_from(dp)
  t['_vision']=[];t['_vision_path']=None
  for p in [self.root/'results/vision'/tid/'metrics.json',self.root/'results/vision'/tid/'metrics.jsonl']:
   if p.exists():t['_vision_path']=self.add(p,True);t['_vision']=rows_from(p);break
  t['_physics']=[];t['_physics_path']=None
  candidates=[]
  if t.get('physics_path'):candidates.append(self.path(t['physics_path']))
  candidates += [t['_processed']/'physics/steps.jsonl',self.root/'physics'/tid/'steps.jsonl',self.root/'datasets/physics'/tid/'steps.jsonl',t['_raw']/'physics/steps.jsonl']
  for p in candidates:
   if p.exists():t['_physics_path']=self.add(p,True);t['_physics']=rows_from(p);break
  exact={}
  for key,role in [('config_path','config'),('model_path','model')]:
   if t.get(key):
    p=self.add(self.path(t[key]),True);exact[str(p)]=role
    if key=='model_path' and len(str(t.get('model_id','')))==64 and sha(p)!=t['model_id']:raise ValueError('Model hash mismatch: '+tid)
  groups={'raw':t['_raw'],'processed':t['_processed'],'ground_truth':t['_gt'],'screenshot':self.path(t.get('screenshots_dir','screenshots/'+tid)),'video':self.path(t.get('videos_dir','videos/'+tid)),'vision_prediction':self.root/'results/vision'/tid,'degradation_analysis':self.root/'results/degradation'/tid}
  if t['_physics_path']:exact[str(t['_physics_path'])]='physics_steps'
  t['_references']={};t['_roles']={}
  for name,hash_value in self.expected.items():
   p=Path(name);role=exact.get(name)
   if role is None:role=next((label for label,d in groups.items() if p==d or d in p.parents),None)
   if role is None and tid in p.parts:role='trial_analysis_artifact'
   if role:t['_references'][name]=hash_value;t['_roles'][name]=role
  self.loaded.append(t)
 def image(self,t,row,kind):
  obs=t['_observations'].get(str(row['frame_id']),{});key={'rgb':'rgb_path','scene':'scene_path','depth_preview':'depth_preview_path'}.get(kind)
  p=self.path(obs[key]) if key and obs.get(key) else t['_raw']/'frames'/('%06d_%s.png'%(int(row['frame_id']),kind))
  self.add(p,True)
  with Image.open(p) as im:return np.asarray(im.convert('RGB')).copy(),p
 def end_parent_check(self):
  for name,expected in self.parent_anchor_hashes.items():
   if sha(name)!=expected:raise ValueError('Old parent artifact changed during new figure generation: '+name)


def time_values(t,rows,vision=False):
 if vision:return [num(r,'acquisition_sim')-t['_t0'] for r in rows]
 return [num(r,'timestamp_sim_local') if finite(r.get('timestamp_sim_local')) else num(r,'timestamp_sim')-t['_t0'] for r in rows]
def label(t):return str(t.get('object_id',t['trial_id']))
def panel(ax,text):ax.axis('off');ax.text(.5,.5,text,ha='center',va='center',wrap=True,transform=ax.transAxes,fontsize=10)
def axes_grid(n,cols=1,width=12,height=3.3):return plt.subplots(n,cols,figsize=(width,height*n),squeeze=False)
def standard(ax,xlabel='Elapsed simulation time (s)',ylabel=''):ax.set(xlabel=xlabel,ylabel=ylabel);ax.grid(alpha=.2)
def series(ax,t,rows,keys,name,vision=False,**kwargs):
 values=[num(r,*keys) for r in rows]
 if any(finite(v) for v in values):ax.plot(time_values(t,rows,vision),values,label=name,**kwargs);return True
 return False

def draw(number,c):
 ts=c.loaded;availability=[];metrics=[]
 if number==1:
  fig,axs=axes_grid(1,len(ts),width=5*len(ts),height=4.5)
  for ax,t in zip(axs[0],ts):
   image,p=c.image(t,t['_rows'][0],'scene');ax.imshow(image);ax.axis('off');ax.set_title(label(t)+' / first new-run frame')
  metrics=['saved_scene']
 elif number==2:
  fig,axs=axes_grid(len(ts),5,width=17,height=3.0)
  for axes,t in zip(axs,ts):
   for ax,stage in zip(axes,PHASES):
    matches=[r for r in t['_rows'] if phase(r)==stage]
    if matches:
     r=matches[0];image,p=c.image(t,r,'rgb');ax.imshow(image);ax.axis('off');ax.set_title('%s / %s\nf=%s, local t=%.3fs'%(label(t),stage,r['frame_id'],time_values(t,[r])[0]),fontsize=8)
    else:panel(ax,label(t)+' / '+stage+'\nNOT OBSERVED');availability.append({'trial_id':t['trial_id'],'stage':stage,'status':'not_observed'})
  metrics=['phase','timestamp_sim','saved_rgb']
 elif number==3:
  fig,axs=axes_grid(len(ts),2,width=14,height=3.5)
  for axes,t in zip(axs,ts):
   rows=t['_physics'] or t['_rows'];a,b=axes
   ok=series(a,t,rows,['gripper_opening_m','gripper_opening'],'actual opening (m)')
   standard(a,ylabel='Actual opening (m)');a.set_title(label(t)+' / '+('dense physical steps' if t['_physics'] else 'render-sampled feedback only'))
   force=False
   for side,color in [('left','#2463a8'),('right','#dc6d29')]:force=series(b,t,rows,['contact_state_gt.'+side+'_force_n',side+'_force_n',side+'_contact_force_n'],side+' simulated force (N)',color=color) or force
   standard(b,ylabel='MuJoCo contact force (N; not real skin force)');b.set_title(label(t))
   if force:b.legend(fontsize=8)
   else:panel(b,'MISSING\nNo recorded bilateral contact force fields');availability.append({'trial_id':t['trial_id'],'metric':'simulated_contact_force','status':'missing'})
   if not ok:availability.append({'trial_id':t['trial_id'],'metric':'actual_opening','status':'missing'})
  metrics=['gripper_opening_m','contact_state_gt.left_force_n','contact_state_gt.right_force_n']
 elif number==4:
  fig,axs=axes_grid(len(ts),2,width=14,height=3.1)
  for axes,t in zip(axs,ts):
   rows=t['_rows'];a,b=axes;series(a,t,rows,['object_visibility_gt'],'visible / projected');standard(a,ylabel='V / P (image-clipped projection)');a.set(ylim=(-.03,1.03),title=label(t));a.legend(fontsize=8)
   times=time_values(t,rows);states=[str(pick(r,'visibility_state',default='unknown')) for r in rows];codes=[0 if not finite(r.get('object_visibility_gt')) else 1 if any(bool(pick(r,k,default=False)) for k in ['projection_touches_border','target_touches_image_border','border_touching','border']) else 2 for r in rows]
   b.scatter(times,codes,s=14);b.set_yticks([0,1,2]);b.set_yticklabels(['no projected region','finite ratio / border','finite ratio']);standard(b,ylabel='FOV/ratio availability');b.set_title('Out of FOV is not full occlusion')
  metrics=['object_visibility_gt','visibility_state','projection_scope','border flags']
 elif number==5:
  fig,axs=axes_grid(len(ts),2,width=14,height=3.2)
  for axes,t in zip(axs,ts):
   a,b=axes;series(a,t,t['_rows'],['valid_depth_ratio'],'valid / visible target');standard(a,ylabel='Offline GT-target depth validity');a.set(ylim=(-.03,1.03),title=label(t))
   ok=series(b,t,t['_vision'],['valid_depth_ratio_in_prediction'],'valid / predicted mask',True)
   if ok:standard(b,ylabel='Deployment predicted-mask depth validity');b.set_ylim(-.03,1.03)
   else:panel(b,'UNAVAILABLE\nNo valid predicted-mask depth ratio\nGT-target ratio is a separate offline metric');availability.append({'trial_id':t['trial_id'],'metric':'predicted_mask_depth_validity','status':'unavailable'})
  metrics=['valid_depth_ratio','valid_depth_ratio_in_prediction']
 elif number==6:
  fig,axs=axes_grid(len(ts),3,width=15,height=3.6)
  for axes,t in zip(axs,ts):
   records=[r for r in t['_vision'] if r.get('predicted_mask_path')]
   selected=records[0] if records else (t['_vision'][0] if t['_vision'] else None)
   frame=str(selected['frame_id']) if selected else str(t['_rows'][0]['frame_id']);r=next((x for x in t['_rows'] if str(x['frame_id'])==frame),t['_rows'][0]);rgb,p=c.image(t,r,'rgb');axes[0].imshow(rgb);axes[0].axis('off');axes[0].set_title(label(t)+' / selected saved RGB')
   if selected and selected.get('predicted_mask_path'):
    pred_path=c.add(c.path(selected['predicted_mask_path']),True)
    if pred_path.suffix=='.npy':mask=np.load(pred_path,allow_pickle=False).astype(bool)
    else:
     with Image.open(pred_path) as im:mask=np.asarray(im.convert('L'))>0
    if mask.shape!=rgb.shape[:2]:raise ValueError('Prediction mask/RGB shape mismatch: '+str(pred_path))
    overlay=rgb.copy();overlay[mask]=(rgb[mask]*.55+np.array([20,230,70])*.45).astype(np.uint8);axes[1].imshow(overlay);axes[1].axis('off');axes[1].set_title('Actual predicted mask; first available prediction')
   else:panel(axes[1],'NO PREDICTED MASK\n'+str(selected.get('prediction_status') if selected else 'prediction not run'));availability.append({'trial_id':t['trial_id'],'metric':'predicted_mask','status':'none_available'})
   truth=t['_truth'].get(str(r['frame_id']),{})
   gt=c.path(truth['mask_path']) if truth.get('mask_path') else t['_gt']/'frames'/('%06d_masks.npz'%int(r['frame_id']))
   if gt.exists():
    c.add(gt,True)
    with np.load(gt,allow_pickle=False) as z:
     key=next((k for k in ['target_visible_mask','visible_mask','visible'] if k in z.files),None)
     if key is None:raise ValueError('Visible GT mask key missing: '+str(gt))
     mask=z[key].astype(bool)
    if mask.shape!=rgb.shape[:2]:raise ValueError('GT mask/RGB shape mismatch: '+str(gt))
    overlay=rgb.copy();overlay[mask]=(rgb[mask]*.55+np.array([230,50,30])*.45).astype(np.uint8);axes[2].imshow(overlay);axes[2].axis('off');axes[2].set_title('Hidden visible-target mask: offline evaluation only')
   else:panel(axes[2],'MISSING HIDDEN MASK');availability.append({'trial_id':t['trial_id'],'metric':'gt_mask','status':'missing'})
  metrics=['predicted_mask','target_visible_mask','prediction_status']
 elif number==7:
  fig,axs=axes_grid(len(ts),2,width=14,height=3.1)
  for axes,t in zip(axs,ts):
   a,b=axes;ok=series(a,t,t['_vision'],['evaluation.mask_iou','mask_iou'],'scheduled actual prediction IoU',True,marker='o',markersize=3)
   if ok:standard(a,ylabel='Offline mask IoU');a.set(ylim=(-.03,1.03),title=label(t));a.legend(fontsize=8)
   else:panel(a,'UNAVAILABLE\nNo scheduled prediction/GT IoU');availability.append({'trial_id':t['trial_id'],'metric':'mask_iou','status':'unavailable'})
   full=[num(r,'evaluation.full_object_pose_error_m','evaluation.fullobject_pose_error_m','fullobject_pose_error','fullobject_pose_error_m') for r in t['_vision']]
   if any(finite(v) for v in full):a2=series(b,t,t['_vision'],['evaluation.full_object_pose_error_m','evaluation.fullobject_pose_error_m','fullobject_pose_error','fullobject_pose_error_m'],'full object pose error',True);standard(b,ylabel='Reported full-object position error (m)')
   else:panel(b,'FULL OBJECT 6D ERROR UNAVAILABLE\nVisible-surface centroid / PCA is a proxy.\nIt is not the object origin or complete object pose.');availability.append({'trial_id':t['trial_id'],'metric':'fullobject_pose_error','status':'unavailable'})
  metrics=['evaluation.mask_iou','fullobject_pose_error','pose_estimation_status']
 elif number==8:
  fig,axs=axes_grid(len(ts),2,width=14,height=3.1)
  for axes,t in zip(axs,ts):
   for ax,keys,title in [(axes[0],['frame_age_sim_s'],'Causal image age (s)'),(axes[1],['continuous_visual_loss_sim_s'],'Continuous visual loss (s)')]:
    ok=series(ax,t,t['_vision'],keys,label(t),True)
    if ok:standard(ax,ylabel=title);ax.set_title(label(t))
    else:panel(ax,'UNAVAILABLE\n'+title);availability.append({'trial_id':t['trial_id'],'metric':keys[0],'status':'unavailable'})
  metrics=['frame_age_sim_s','continuous_visual_loss_sim_s','tracking_status']
 elif number==9:
  if any(t['_degradation'] for t in ts):
   fig,axs=axes_grid(len(ts),3,width=18,height=3.4)
   names={'A_ideal':'A ideal','B1_local_template_transfer':'B1 local template transfer (assumption)','C_spatial_assumed':'C spatial assumption','C_temporal_assumed':'C temporal assumption'}
   colors={'A_ideal':'#111111','B1_local_template_transfer':'#9b4d96','C_spatial_assumed':'#177a53','C_temporal_assumed':'#be690e'}
   for axes,t in zip(axs,ts):
    data=t['_degradation'];a,b,scope=axes
    if not data:
     panel(a,'MISSING DEGRADATION METRICS');panel(b,'MISSING DEGRADATION METRICS')
    for condition in ['A_ideal','B1_local_template_transfer','C_spatial_assumed','C_temporal_assumed']:
     selected=[r for r in data if r.get('condition_id')==condition]
     if not selected:continue
     selected=[dict(r,valid_depth_ratio_in_support=None,valid_depth_ratio_visible_target_gt=None) if r.get('present') is False else r for r in selected]
     if condition=='B1_local_template_transfer' and any(r.get('transfer_assumption') is not True or r.get('calibrated_for_dynamic_scene') is not False for r in selected):raise ValueError('B1 transfer applicability flags missing or invalid: '+t['trial_id'])
     for ax,key in [(a,'valid_depth_ratio_in_support'),(b,'valid_depth_ratio_visible_target_gt')]:
      series(ax,t,selected,[key],names[condition],color=colors[condition],marker='o',markersize=2,linewidth=1.0)
    standard(a,ylabel='Valid depth / camera support pixels');a.set(ylim=(-.03,1.03),title=label(t)+' / deployment whole-support domain')
    standard(b,ylabel='Valid depth / visible target pixels (GT)');b.set(ylim=(-.03,1.03),title='Offline target domain; no visible target => missing')
    if a.get_legend_handles_labels()[0]:a.legend(fontsize=6,loc='best')
    panel(scope,'B1: local measured-template transfer stress test\ntransfer_assumption = true\ncalibrated_for_dynamic_scene = false\n\nIt is not a measured new-object failure rate.\nB0 same-condition historical replay stays separate.\nC uses explicit spatial / temporal assumptions.')
    availability.append({'trial_id':t['trial_id'],'metric':'degradation_comparison','status':'recorded_conditions','condition_ids':sorted(set(r.get('condition_id','unknown') for r in data))})
  else:
   fig,axs=axes_grid(2,2,width=14,height=3.2)
   texts=[('A / ideal','Original rendered RGB-D remains unchanged.\nIdeal depth is not measured D405 performance.'),('B0 / same historical condition','Measured template origin / support is traceable.\nSame-domain historical replay only.\nIt does not calibrate new synthetic objects.'),('B1 / local measured-template transfer stress test','transfer_assumption = true\ncalibrated_for_dynamic_scene = false\nTransferred pattern is a sensitivity assumption.\nIt does not estimate new-scene failure probability.'),('C / explicit parameter sensitivity','Noise, boundaries, delay and dropout require\nparameter distribution / seed / phase records.\nUnidentified parameters remain assumptions.')]
   for ax,(title,text) in zip(axs.flat,texts):panel(ax,text);ax.set_title(title,fontsize=11)
   availability.append({'metric':'degradation_evidence','status':'scope_panel_only','note':'Scope diagram does not claim A/B/C execution; no degradation metrics were present.'})
  metrics=['condition_id','valid_depth_ratio_in_support','valid_depth_ratio_visible_target_gt','parameter_source','transfer_assumption','calibrated_for_dynamic_scene']
 elif number==10:
  fig,axs=axes_grid(1,1,width=13,height=max(4,len(ts)*1.1+2));ax=axs[0,0];matrix=np.zeros((len(ts),5))
  for i,t in enumerate(ts):
   found={phase(r) for r in t['_rows']};matrix[i]=[1 if p in found else 0 for p in PHASES]
   for stage,present in zip(PHASES,matrix[i]):
    if not present:availability.append({'trial_id':t['trial_id'],'stage':stage,'status':'not_observed'})
  ax.imshow(matrix,vmin=0,vmax=1,aspect='auto',interpolation='nearest',cmap='Blues');ax.set_xticks(range(5));ax.set_xticklabels(PHASES);ax.set_yticks(range(len(ts)));ax.set_yticklabels([label(t) for t in ts]);ax.set_title('Stage labels present in new saved observations; S4 acceptance still requires hold criteria')
  for i in range(len(ts)):
   for j in range(5):ax.text(j,i,'observed' if matrix[i,j] else 'MISSING',ha='center',va='center',color='white' if matrix[i,j] else 'black')
  metrics=['phase','quality_report','stage_acceptance']
 else:raise ValueError('Unknown figure number')
 fig.suptitle(TITLES[number],fontsize=14,y=.985);fig.text(.5,.015,'P3-R synthetic-object component evidence; no lift, real-robot result, or complete unknown-grasp acceptance.',ha='center',fontsize=8,color='#444444');fig.subplots_adjust(top=.88,bottom=.11,hspace=.48,wspace=.28)
 return fig,metrics,availability


def current_commit(root):
 try:return subprocess.check_output(['git','-C',str(root),'rev-parse','HEAD'],text=True,stderr=subprocess.DEVNULL).strip()
 except (OSError,subprocess.CalledProcessError):return None


def generate(root,out,numbers=None,software_fixture=False):
 root=Path(root).resolve();out=Path(out).resolve();numbers=numbers or list(range(1,11))
 if software_fixture:
  if not str(root).startswith('/tmp/p3r_fixture_'):raise RuntimeError('Fixture bypass requires explicit temporary fixture root')
 else:check_storage(root,out)
 execution_gate(root,software_fixture)
 plotting(root);out.mkdir(parents=True,exist_ok=True)
 try:
  c=Context(root);source=[Path(__file__).resolve()]+sorted(Path(__file__).parent.glob('figure_[0-9][0-9]_*.py'))
  for p in [root/'scripts/rebuild_all_figures.py',root/'project/scripts/storage_guard.py',root/'project/scripts/deadline_guard.py']:
   if p.is_file():source.append(p)
  code={str(p):sha(p) for p in source};entries=[];now=dt.datetime.now(dt.timezone.utc).isoformat();commit=current_commit(root)
  for n in numbers:
   execution_gate(root,software_fixture)
   c.used=set();fig,metrics,availability=draw(n,c);fid='p3r_figure_%02d'%n;stem=fid+'_'+NAMES[n];png=out/'thesis_png'/(stem+'.png');pdf=out/'thesis_pdf'/(stem+'.pdf');png.parent.mkdir(parents=True,exist_ok=True);pdf.parent.mkdir(parents=True,exist_ok=True)
   execution_gate(root,software_fixture)
   fig.savefig(png,dpi=180,metadata={'Software':'P3-R saved-data figure generator','Title':TITLES[n]});fixed=dt.datetime(2000,1,1,tzinfo=dt.timezone.utc);execution_gate(root,software_fixture);fig.savefig(pdf,metadata={'Creator':'P3-R figure generator','Producer':'Matplotlib','Title':TITLES[n],'CreationDate':fixed,'ModDate':fixed});plt.close(fig)
   direct={str(t['_metrics']):sha(t['_metrics']) for t in c.loaded}
   for t in c.loaded:
    for key in ['_vision_path','_physics_path','_degradation_path']:
     if t.get(key):direct[str(t[key])]=sha(t[key])
   direct.update({p:c.hashes[p] for p in sorted(c.used)})
   entries.append({'figure_id':fid,'title':TITLES[n],'thesis_figure_number':None,'script_path':str(Path(__file__).parent/('figure_%02d_%s.py'%(n,NAMES[n]))),'engine_path':str(Path(__file__).resolve()),'script_sha256':code,'input_manifests':c.manifests,'direct_input_sha256':direct,'trial_provenance':{t['trial_id']:{'files':t['_references'],'roles':t['_roles'],'object_id':t.get('object_id'),'config_path':t.get('config_path'),'model_path':t.get('model_path'),'model_id':t.get('model_id'),'source_commit':t.get('source_commit')} for t in c.loaded},'metrics':metrics,'availability':availability,'scope':c.exp.get('scope'),'new_physics_steps':c.exp.get('new_physics_steps'),'git_commit':commit,'python_environment':{'python':platform.python_version(),'numpy':np.__version__,'matplotlib':mpl.__version__,'pillow':Image.__version__},'generated_at':now,'processing_parameters':{'png_dpi':180,'interpolation':'none','unavailable_not_imputed':True,'phase_frame_selection':'first actually saved frame per S0-S4','mask_frame_selection':'first actual predicted-mask output; fallback first vision record','out_of_fov_not_occlusion':True},'png_path':str(png),'pdf_path':str(pdf),'sha256':{'png':sha(png),'pdf':sha(pdf)}})
  previous={};mp=out/'manifests/figure_manifest.json'
  if mp.exists():previous={x['figure_id']:x for x in read(mp).get('figures',[])}
  previous.update({e['figure_id']:e for e in entries});all_entries=[previous[k] for k in sorted(previous)]
  fm={'schema':1,'version':'P3-R','root':str(root),'figures':all_entries,'input_manifest_sha256':c.manifests,'verified_artifact_count':len(c.expected),'input_integrity_sha256':c.hashes,'raw_files_sha256_verified':True,'old_parent_anchors_verified':len(c.parent_anchor_hashes),'old_parent_outputs_modified':False}
  execution_gate(root,software_fixture);c.end_parent_check();write(mp,fm);write(out/'figure_manifest.json',fm)
  csvpath=out/'manifests/data_lineage.csv';cols=['figure_id','figure_path','script_path','input_data_path','trial_id','object_id','metric','config_path','source_commit','generated_at','sha256','input_sha256','input_role']
  with csvpath.open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=cols);w.writeheader()
   for e in all_entries:
    for t in c.loaded:
     for p,h in sorted(t['_references'].items()):w.writerow(dict(figure_id=e['figure_id'],figure_path=e['png_path'],script_path=e['script_path'],input_data_path=p,trial_id=t['trial_id'],object_id=t.get('object_id'),metric=';'.join(e['metrics']),config_path=t.get('config_path'),source_commit=t.get('source_commit') or commit,generated_at=e['generated_at'],sha256=e['sha256']['png'],input_sha256=h,input_role=t['_roles'][p]))
    owned=set(p for t in c.loaded for p in t['_references'])
    for p,h in sorted(c.expected.items()):
     if p not in owned:w.writerow(dict(figure_id=e['figure_id'],figure_path=e['png_path'],script_path=e['script_path'],input_data_path=p,trial_id='',object_id='',metric=';'.join(e['metrics']),config_path='',source_commit=commit,generated_at=e['generated_at'],sha256=e['sha256']['png'],input_sha256=h,input_role='shared_run_artifact'))
  (out/'data_lineage.csv').write_bytes(csvpath.read_bytes())
  for p in source:q=out/'source'/p.name;q.parent.mkdir(parents=True,exist_ok=True);q.write_bytes(p.read_bytes())
  write(out/'source/source_manifest.json',code);write(out/'manifests/rebuild_result.json',{'status':'PASS','figures_generated':len(entries),'file_count':2*len(entries),'old_parent_anchors_unchanged':True,'scope':'saved-artifact figure regeneration only'})
  return entries
 except Exception as exc:
  write(out/'manifests/rebuild_result.json',{'status':'PAUSED' if 'PauseRequested' in type(exc).__name__ else 'FAIL','error':str(exc),'type':type(exc).__name__,'fabricated_data':False})
  if 'entries' in locals():write(out/'manifests/partial_figures.json',{'status':'incomplete','completed_figures':entries,'note':'Only completed images listed; no full reconstruction acceptance'})
  raise


def main(numbers=None):
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[2]);p.add_argument('--output-dir',type=Path);a=p.parse_args();out=a.output_dir or a.root/'figures';es=generate(a.root,out,numbers)
 if a.output_dir is None:
  for name in ['figure_manifest.json','data_lineage.csv']:(a.root/name).write_bytes((out/name).read_bytes())
 print(json.dumps({'status':'PASS','figures':len(es),'output_dir':str(out)}))

if __name__=='__main__':main()
