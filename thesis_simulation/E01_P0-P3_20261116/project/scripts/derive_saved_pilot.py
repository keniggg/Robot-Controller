"""Small observation-only derivations of frozen P3 pilot; no physics or ROS."""
import argparse,csv,datetime,hashlib,json,os,subprocess,sys,time,uuid
from pathlib import Path
import numpy as np


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()


def save(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def bound(root,path):
    p=(root/path).resolve()
    if p!=root and root not in p.parents:raise ValueError('path_outside_independent_project')
    return p


def load_public_observations(root,trial,max_frames):
    """Whitelist public observation fields; never load metrics/GT arrays."""
    raw=bound(root,trial['raw_dir']);rows=[]
    for p in sorted(raw.glob('*_observation.json')):
        d=json.loads(p.read_text());rgb=bound(root,d['rgb_path']);depth=bound(root,d['depth_path'])
        rows.append({'frame_id':int(d['frame_id']),'timestamp_sim':float(d['timestamp_sim']),
                     'timestamp_wall':d.get('timestamp_wall'),'simulation_phase':d.get('simulation_phase'),
                     'camera_id':d.get('camera_id'),'rgb_path':str(rgb.relative_to(root)),
                     'depth_path':str(depth.relative_to(root)),'observation_path':str(p.relative_to(root)),
                     'observation_sha256':sha(p),'rgb_sha256':sha(rgb),'depth_sha256':sha(depth)})
    if not rows:raise ValueError('no_public_saved_observations')
    indices=sorted(set(np.linspace(0,len(rows)-1,min(max_frames,len(rows))).astype(int).tolist()))
    chosen=[rows[i] for i in indices]
    if any(b['timestamp_sim']<=a['timestamp_sim'] or b['frame_id']<=a['frame_id'] for a,b in zip(chosen,chosen[1:])):raise ValueError('saved_frames_not_in_strict_acquisition_order')
    return chosen


def check_config(cfg):
    if not 1<=cfg['max_trials']<=3 or not 1<=cfg['max_frames_per_trial']<=32:raise ValueError('P3_bounded_derivation_budget_exceeded')
    conditions=cfg['spatial_conditions'];ids=[x['condition_id'] for x in conditions]
    if len(ids)!=len(set(ids)) or len(conditions)>4:raise ValueError('duplicate_condition_or_budget_exceeded')
    if sum(x['parameters']['mode']=='parameter_sensitivity' for x in conditions)>3:raise ValueError('at_most_three_hypothetical_spatial_conditions')
    if not any(x['parameters']['mode']=='ideal' for x in conditions):raise ValueError('ideal_baseline_required')
    for c in conditions:
        if c['parameters']['mode'] not in ['ideal','parameter_sensitivity']:raise ValueError('empirical_replay_disallowed_for_different_scene_conditions')
        if not c.get('parameter_source'):raise ValueError('parameter_provenance_required')
        if '/' in c['condition_id'] or c['condition_id'] in ['.','..']:raise ValueError('condition_id_invalid')
    if cfg.get('empirical_mask_replay',{}).get('enabled'):raise ValueError('empirical_templates_not_authorized_for_this_synthetic_scene')
    low,high=cfg['depth_metric_range_m']
    if not np.isfinite([low,high]).all() or low<0 or high<=low:raise ValueError('invalid_operating_range')


def metrics(depth,baseline,support,range_m):
    low,high=range_m;valid=support&np.isfinite(depth)&(depth>=low)&(depth<=high)&(depth>0)
    common=valid&np.isfinite(baseline)&(baseline>=low)&(baseline<=high)&(baseline>0)
    return {'support_pixels':int(support.sum()),'valid_depth_pixels_in_operating_range':int(valid.sum()),
            'valid_depth_ratio_in_support':float(valid.sum()/support.sum()) if support.any() else None,
            'zero_ratio_in_support':float(((depth==0)&support).sum()/support.sum()) if support.any() else None,
            'mean_abs_difference_to_saved_ideal_m':float(np.mean(np.abs(depth[common]-baseline[common]))) if common.any() else None,
            'difference_reference':'saved_ideal_MuJoCo_depth_not_real_camera_error'}


def independent_commit(root):
    p=subprocess.run(['git','-C',str(root),'rev-parse','HEAD'],capture_output=True,text=True,env=dict(os.environ,GIT_OPTIONAL_LOCKS='0'))
    return p.stdout.strip() if p.returncode==0 else None


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--root',required=True,type=Path);ap.add_argument('--config',type=Path);ap.add_argument('--validate-only',action='store_true');a=ap.parse_args();root=a.root.resolve(strict=True)
    sys.path[:0]=[str(root/'project/perception'),str(root/'project/scripts'),str(Path(__file__).parent)]
    from degradation import apply_spatial,TemporalDegrader
    config_path=(a.config or root/'project/configs/degradation_pilot.json').resolve();cfg=json.loads(config_path.read_text());check_config(cfg)
    manifest_path=root/'experiment_manifest.json';manifest=json.loads(manifest_path.read_text());trials=manifest['trials'][:cfg['max_trials']]
    selected=[(t,load_public_observations(root,t,cfg['max_frames_per_trial'])) for t in trials]
    if a.validate_only:
        print(json.dumps({'valid':True,'trials':len(selected),'selected_frames':[len(x[1]) for x in selected],'observations_only':True,'empirical_replay':False}));return
    if not str(root).startswith('/home/zhuyupei/ssd_data/大论文/'):raise RuntimeError('all_derived_data_must_be_saved_to_requested_SSD_thesis_folder')
    from storage_guard import verify
    verify(root)
    import cv2
    run='saved_derivation_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:8]
    out=root/'datasets/processed/E01_derived'/run;out.mkdir(parents=True,exist_ok=False);save(out/'config.json',cfg)
    begin=time.perf_counter();cpu=time.process_time();rows=[];input_hashes={};trial_results=[]
    for trial,observations in selected:
        verify(root);trial_id=trial['trial_id'];td=out/trial_id;td.mkdir()
        temporal_spec=cfg.get('temporal_condition');temporal=TemporalDegrader(temporal_spec['parameters']) if temporal_spec else None;temporal_rows=[];frame_lookup={x['frame_id']:x for x in observations}
        for public in observations:
            rgbp=root/public['rgb_path'];depthp=root/public['depth_path'];rgb_bgr=cv2.imread(str(rgbp),cv2.IMREAD_COLOR)
            if rgb_bgr is None:raise ValueError('saved_rgb_read_failed')
            rgb=rgb_bgr[:,:,::-1].copy();depth=np.load(depthp,allow_pickle=False)
            if depth.dtype!=np.float32:raise ValueError('saved_depth_float32_meter_contract_required')
            for k,p in [('rgb_sha256',rgbp),('depth_sha256',depthp),('observation_sha256',root/public['observation_path'])]:
                if sha(p)!=public[k]:raise ValueError('source_changed_during_derivation')
                input_hashes[str(p.relative_to(root))]=public[k]
            for condition in cfg['spatial_conditions']:
                result=apply_spatial(rgb,depth,condition['parameters'],public['frame_id'])
                dest=td/condition['condition_id'];dest.mkdir(exist_ok=True);dp=dest/(f"{public['frame_id']:03d}_depth.npy");np.save(dp,result['depth_m'],allow_pickle=False)
                row={'run_id':run,'trial_id':trial_id,'source_commit':trial.get('source_commit'),'object_id':trial['object_id'],'frame_id':public['frame_id'],'source_frame_id':public['frame_id'],
                     'condition_id':condition['condition_id'],'parameter_source':condition['parameter_source'],'seed':condition['parameters']['seed'],
                     'present':True,'depth_present':True,'acquisition_sim':public['timestamp_sim'],'delivery_sim':public['timestamp_sim'],'frame_age':0.,
                     'source_timestamp_wall':public['timestamp_wall'],'time_domain':'simulation_seconds','simulation_phase':public['simulation_phase'],
                     'source_rgb_path':public['rgb_path'],'source_depth_path':public['depth_path'],'source_depth_sha256':public['depth_sha256'],
                     'derived_depth_path':str(dp.relative_to(root)),'derived_depth_sha256':sha(dp),'provenance':result['provenance'],
                     **metrics(result['depth_m'],depth,result['support_mask'],cfg['depth_metric_range_m'])}
                save(dp.with_suffix('.json'),row);rows.append(row)
            if temporal:
                packet=temporal.process(public['frame_id'],public['timestamp_sim'],rgb,depth)
                packet.pop('rgb');derived=packet.pop('depth_m');packet.update(run_id=run,trial_id=trial_id,source_commit=trial.get('source_commit'),object_id=trial['object_id'],condition_id=temporal_spec['condition_id'],simulation_phase=public['simulation_phase'],source_timestamp_wall=public['timestamp_wall'])
                if packet['source_frame_id'] is not None:
                    src=frame_lookup[packet['source_frame_id']];packet.update(source_rgb_path=src['rgb_path'],source_rgb_sha256=src['rgb_sha256'])
                if packet['depth_source_frame_id'] is not None:
                    src=frame_lookup[packet['depth_source_frame_id']];packet.update(source_depth_path=src['depth_path'],source_depth_sha256=src['depth_sha256'])
                if derived is not None:
                    dest=td/temporal_spec['condition_id'];dest.mkdir(exist_ok=True);dp=dest/(f"{public['frame_id']:03d}_depth.npy");np.save(dp,derived,allow_pickle=False);packet.update(derived_depth_path=str(dp.relative_to(root)),derived_depth_sha256=sha(dp))
                packet.update(parameter_source=temporal_spec['parameter_source'],sparse_source_warning='lag_frames counts selected saved observations; no measured regular camera acquisition rate is inferred')
                temporal_rows.append(packet)
        save(td/'temporal_packets.json',temporal_rows);save(td/'selected_public_sources.json',observations)
        trial_results.append({'trial_id':trial_id,'object_id':trial['object_id'],'selected_frames':len(observations),'spatial_records':sum(x['trial_id']==trial_id for x in rows),'temporal_packets':len(temporal_rows),'present_packets':sum(x['present'] for x in temporal_rows),'repeated_packets':sum(x['repeated'] for x in temporal_rows),'dropped_packets':sum(not x['present'] for x in temporal_rows)})
    # Re-read every selected source after all writes to prove derivations did not mutate raw observations.
    unchanged=all(sha(root/p)==h for p,h in input_hashes.items())
    if not unchanged:raise RuntimeError('saved_raw_source_mutated')
    save(out/'spatial_metrics.json',rows)
    keys=['run_id','trial_id','source_commit','object_id','frame_id','condition_id','parameter_source','seed','acquisition_sim','delivery_sim','frame_age','valid_depth_ratio_in_support','zero_ratio_in_support','mean_abs_difference_to_saved_ideal_m','source_depth_path','source_depth_sha256','derived_depth_path','derived_depth_sha256']
    with (out/'spatial_metrics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,keys,extrasaction='ignore');w.writeheader();w.writerows(rows)
    result={'schema':1,'run_id':run,'wall_generated_at_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'scope':cfg['scope'],'run_directory':str(out.relative_to(root)),
            'experiment_manifest_path':'experiment_manifest.json','experiment_manifest_sha256':sha(manifest_path),'config_source_path':str(config_path),'config_source_sha256':sha(config_path),
            'module_source_sha256':sha(Path(sys.modules['degradation'].__file__)),'script_sha256':sha(Path(__file__)),
            'source_commits_by_trial':{t['trial_id']:t.get('source_commit') for t,_ in selected},'independent_project_commit':independent_commit(root),
            'python_version':sys.version,'numpy_version':np.__version__,'opencv_version':cv2.__version__,
            'trials':trial_results,'source_hashes_before_and_after':input_hashes,'source_unchanged':unchanged,'uses_hidden_ground_truth':False,'empirical_templates_applied':False,
            'formal_E01_started':False,'new_physics_steps':0,'hardware_connected':False,'wall_seconds':time.perf_counter()-begin,'cpu_seconds':time.process_time()-cpu,
            'artifacts':{str(p.relative_to(root)):sha(p) for p in out.rglob('*') if p.is_file()}}
    save(out/'derived_manifest.json',result);save(root/'results/E01/latest_saved_derivation.json',result)
    print(json.dumps({k:result[k] for k in ['run_id','run_directory','trials','source_unchanged','wall_seconds']},ensure_ascii=False))
if __name__=='__main__':main()
