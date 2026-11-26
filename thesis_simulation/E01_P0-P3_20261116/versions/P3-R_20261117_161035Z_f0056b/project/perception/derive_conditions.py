"""New P3-R A/B1/C saved-observation stress tests, no physics/inference/GT model input."""
from pathlib import Path
import argparse,datetime,hashlib,json,os,sys,time,signal
import numpy as np

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,v):p=Path(p);p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def main():
 p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);a=p.parse_args();r=a.root.resolve();sys.path[:0]=[str(r/'project/scripts'),str(r/'project/perception')]
 from storage_guard import verify
 from deadline_guard import check,PauseRequested
 from conditions import LocalBank,ideal_support,transfer_template,quality
 from degradation import apply_spatial,TemporalDegrader
 verify(r);check(r);os.chdir(r/'logs')
 def sig(signum,frame):save(r/'logs/USER_PAUSE_REQUESTED.json',{'reason':'signal_to_condition_writer','signal':signum})
 signal.signal(signal.SIGINT,sig)
 parent=Path(json.loads((r/'parent_binding.json').read_text())['parent_root']);exp=json.loads((r/'experiment_manifest.json').read_text());bank=LocalBank(r/'inputs/history_masks/mask_bank_index.json','A_20261024T021137Z_c8104cea')
 cfg={'regular_frame_stride':5,'selection_seed':17,'depth_metric_range_m':[.03,2.],'A':'ideal same-raster output with explicitly known rectification structural support','B1':{'source':'one real short-burst spatial mask bank','transfer_assumption':True,'calibrated_for_dynamic_scene':False},'C_spatial':{'mode':'parameter_sensitivity','seed':29,'depth_noise_sigma_m':.001,'dropout_probability':.10,'block_size_px':8,'outlier_probability':.01,'outlier_offset_m':.01},'C_temporal':{'seed':41,'drop_probability':.1,'repeat_probability':.1,'delay_s':.1,'delay_jitter_s':.02,'depth_lag_frames':1},'parameter_sources':{'C':'hypotheses, not D405/network calibration','B1':'measured local spatial pattern, assumed transfer to synthetic dynamics'},'lag_frame_scope':'one selected regular camera observation, not one full-rate15Hz frame','scope':'finite new dynamic observations only; no new physics or model training'}
 cfgpath=r/'project/configs/degradation_conditions.json'
 if cfgpath.exists():raise RuntimeError('condition config exists; no overwrite')
 save(cfgpath,cfg);out=r/'results/degradation';out.mkdir(parents=True,exist_ok=False);start=time.perf_counter();manifest={'schema':1,'scope':cfg['scope'],'config_path':str(cfgpath.relative_to(r)),'config_sha256':sha(cfgpath),'experiment_manifest_sha256':sha(r/'experiment_manifest.json'),'trials':[],'input_files':{},'files':{},'hardware_connected':False,'new_physics_steps':0,'old_degradation_guard_modified':False};active=[];paused=False
 for ip in (r/'inputs/history_masks').glob('*'):
  if ip.is_file():manifest['input_files'][str(ip.relative_to(r))]=sha(ip)
 manifest['input_files'][str(cfgpath.relative_to(r))]=sha(cfgpath)
 for ip in [r/'project/perception/conditions.py',r/'project/perception/degradation.py',Path(__file__)]:manifest['input_files'][str(ip.relative_to(r))]=sha(ip)
 try:
  import cv2
  for trial in exp['trials']:
   check(r);tid=trial['trial_id'];td=out/tid;td.mkdir();public=[json.loads(x) for x in (r/trial['raw_dir']/'observations.jsonl').read_text().splitlines() if x];gts={int(x['frame_id']):x for x in (json.loads(v) for v in (r/trial['ground_truth_dir']/'frames.jsonl').read_text().splitlines() if v)}
   visionp=r/'results/vision'/tid/'prediction_metrics.json';preds={int(x['frame_id']):x for x in json.loads(visionp.read_text())} if visionp.exists() else {}
   selected=[];regular=0
   for row in public:
    if not row['regular_sample']:continue
    if regular%5==0:selected.append(row)
    regular+=1
   temporal=TemporalDegrader(cfg['C_temporal']);rows=[];active=rows
   for ob in selected:
    check(r);f=int(ob['frame_id']);t=float(ob['timestamp_sim']);rgbp=r/ob['rgb_path'];depthp=r/ob['depth_path'];raw=np.load(depthp,allow_pickle=False);rgb=cv2.imread(str(rgbp))[:,:,::-1].copy();support=bank.support
    manifest['input_files'][ob['rgb_path']]=sha(rgbp);manifest['input_files'][ob['depth_path']]=sha(depthp)
    # No GT is supplied to ideal_support, template transfer, spatial noise or temporal transport.
    A=ideal_support(raw,support);loss,source=bank.choose(f,cfg['selection_seed']);B,prov=transfer_template(A,loss,support,source,explicit_transfer=True);C=apply_spatial(rgb,A,cfg['C_spatial'],f,support_mask=support)['depth_m'];packet=temporal.process(f,t,rgb,C)
    surfaces=[('A_ideal',A,{'transfer_assumption':False,'calibrated_for_dynamic_scene':False},None),('B1_local_template_transfer',B,prov,None),('C_spatial_assumed',C,{'transfer_assumption':False,'calibrated_for_dynamic_scene':False,'parameter_source':'hypothesis_not_D405_calibration'},None),('C_temporal_assumed',packet['depth_m'],{'transfer_assumption':False,'calibrated_for_dynamic_scene':False,'parameter_source':'hypothesis_not_measured_delay_or_loss'},packet)]
    # Hidden masks are opened only in this evaluation block, after transforms.
    gt=gts[f];maskp=r/gt['mask_path'];manifest['input_files'][gt['mask_path']]=sha(maskp)
    with np.load(maskp,allow_pickle=False) as z:visible=z['target_visible_mask'].copy()
    fresh=preds.get(f,{});pred=None
    if fresh.get('predicted_mask_path'):pred=np.load(r/fresh['predicted_mask_path'],allow_pickle=False)
    for condition,depth,provenance,tp in surfaces:
     record={'frame_id':f,'timestamp_sim':t,'timestamp_sim_local':ob['timestamp_sim_local'],'phase':ob['phase'],'condition_id':condition,'trial_id':tid,'object_id':trial['object_id'],'source_frame_id':tp['source_frame_id'] if tp else f,'depth_source_frame_id':tp['depth_source_frame_id'] if tp else f,'present':bool(tp['present']) if tp else True,'depth_present':bool(tp['depth_present']) if tp else True,'acquisition_sim':tp['acquisition_sim'] if tp else t,'delivery_sim':tp['delivery_sim'] if tp else t,'frame_age_sim_s':tp['frame_age'] if tp else 0.,'depth_frame_age_sim_s':tp['depth_frame_age'] if tp else 0.,'seed':cfg['selection_seed'] if condition.startswith('B1') else cfg['C_temporal']['seed'] if tp else cfg['C_spatial']['seed'] if condition.startswith('C') else 17,'source_rgb_path':ob['rgb_path'],'source_depth_path':ob['depth_path'],'source_depth_sha256':sha(depthp),'rgb_model_predictions_reused':True,'RGB_unchanged_under_depth_only_conditions':True,'provenance':provenance,**{k:v for k,v in provenance.items() if k in ['transfer_assumption','calibrated_for_dynamic_scene']}}
     if depth is not None:
      dest=td/condition/(f'{f:06d}_depth.npy');dest.parent.mkdir(exist_ok=True);np.save(dest,depth,allow_pickle=False);record.update(derived_depth_path=str(dest.relative_to(r)),derived_depth_sha256=sha(dest));record.update(quality(depth,support,visible,pred if tp is None else None))
     else:record.update(derived_depth_path=None,valid_depth_ratio_in_support=None,valid_depth_ratio_visible_target_gt=None,mask_pred_valid_depth_ratio=None)
     if tp:record.update(repeated=tp['repeated'],reason=tp['reason'],GT_evaluation_reference='current acquisition view; asynchronous source causes explicitly different depth provenance')
     rows.append(record)
    if sha(depthp)!=manifest['input_files'][ob['depth_path']]:raise RuntimeError('raw source mutated')
    save(td/'progress.json',{'selected_frames_completed':len(rows)//4,'last_frame_id':f})
   save(td/'metrics.json',rows);manifest['trials'].append({'trial_id':tid,'object_id':trial['object_id'],'metrics_path':str((td/'metrics.json').relative_to(r)),'selected_frames':len(selected),'condition_rows':len(rows)})
 except PauseRequested as ex:
  paused=True;save(out/'pause_checkpoint.json',{'reason':str(ex),'active_rows':active,'completed_trials':manifest['trials'],'automatic_resume':False})
 manifest.update(status='PAUSED_BY_USER' if paused else 'COMPLETED',wall_seconds=time.perf_counter()-start,uses_GT_as_model_input=False,B1_transfer_assumption=True,calibrated_for_dynamic_scene=False,source_inputs_unchanged=all(sha(r/p)==h for p,h in manifest['input_files'].items()),script_sha256=sha(__file__),module_sha256=sha(Path(__file__).with_name('conditions.py')) if Path(__file__).with_name('conditions.py').exists() else sha(r/'project/perception/conditions.py'))
 manifest['files']={str(p.relative_to(r)):sha(p) for p in out.rglob('*') if p.is_file()};save(out/'manifest.json',manifest);print(json.dumps({k:manifest[k] for k in ['status','trials','wall_seconds','source_inputs_unchanged','B1_transfer_assumption']},ensure_ascii=False))
 if paused:raise SystemExit(75)
if __name__=='__main__':main()
