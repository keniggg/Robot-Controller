"""P3-R real-YOLO offline observation validation; never physics/device control."""
from pathlib import Path
import argparse,datetime,hashlib,json,os,sys,time,csv
import numpy as np


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for c in iter(lambda:f.read(1048576),b''):h.update(c)
    return h.hexdigest()


def save(path,value):
    p=Path(path);p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def bound(root,path):
    p=(root/Path(path)).resolve()
    if root not in p.parents:raise ValueError('path_outside_bound_root')
    return p


def observer(root,base,predict_every):
    from visual_observer import VisualObserver
    weight=base/'source_snapshot/active_worktree/carton_segment_model/best.pt'
    source=base/'source_snapshot/active_worktree/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/yolov8_detector.py'
    return VisualObserver(weight,source,root/'logs/vision_runtime',predict_every=predict_every)


def historical_probe(root,base):
    import cv2
    from visual_observer import VisualObserver
    folder=base/'camera_history/rgbd_samples'
    choices=sorted(folder.glob('A_*/frames/000000'))
    if not choices:raise ValueError('selected_real_history_frame_not_available')
    source=choices[0];rgbp=source/'rgb.png';depthp=source/'depth_rectified_unfiltered.npy';meta=source/'upstream_metadata.json'
    if not depthp.exists():
        options=list(source.glob('*rectified*unfiltered*.npy'))
        if len(options)!=1:raise ValueError('unique_rectified_unfiltered_plane_required')
        depthp=options[0]
    profile=json.loads(meta.read_text());K=profile.get('runtime',{}).get('geometry_intrinsics')
    if K is None:
        # Metadata schema is frozen but the camera audit has already extracted it.
        profiles=json.loads((base/'camera_history/inventory/d405/camera_profiles.json').read_text())
        found=next(x for x in profiles if Path(x['session']).name==source.parents[1].name)
        K=found['profile']['geometry_intrinsics'];scale=found['profile']['depth_scale_m_per_unit']
    else:scale=profile['runtime']['depth_scale_m_per_unit']
    rgb=cv2.imread(str(rgbp));depth_raw=np.load(depthp,allow_pickle=False);depth=depth_raw.astype(np.float32)*np.float32(scale)
    bank=base/'camera_history/quality_analysis/history_masks';bank_index=json.loads((bank/'mask_bank_index.json').read_text());supportp=bank/bank_index['support_path']
    if sha(supportp)!=bank_index['support_sha256']:raise ValueError('historical_support_hash_mismatch')
    with np.load(supportp,allow_pickle=False) as support_archive:support=support_archive['depth_support_mask'].copy()
    if support.shape!=depth.shape or int(support.sum())!=307200:raise ValueError('historical_support_domain_mismatch')
    obs=observer(root,base,1);data,mask=obs.observe(rgb[:,:,::-1].copy(),depth,K,0,0.,0.,depth_support_mask=support)
    out=root/'results/vision_history_probe';out.mkdir(parents=True,exist_ok=False)
    if mask is not None:np.save(out/'predicted_mask.npy',mask,allow_pickle=False)
    result={'scope':'one saved real historical RGB-D frame; not a new dynamic trial, physical run, or annotated segmentation-accuracy test','source_rgb_path':str(rgbp),'source_rgb_sha256':sha(rgbp),'source_depth_path':str(depthp),'source_depth_sha256':sha(depthp),'depth_scale_m_per_unit':scale,'source_support_path':str(supportp),'source_support_sha256':sha(supportp),'source_metadata_path':str(meta),'source_metadata_sha256':sha(meta),'observation':data,'predictor':obs.provenance,'predicted_mask_path':str((out/'predicted_mask.npy').relative_to(root)) if mask is not None else None,'ground_truth_mask_available':False,'semantic_class_training_instance_membership_verified':False,'hardware_connected':False,'training':False}
    save(out/'availability.json',result);print(json.dumps({'historical_probe':data['prediction_status'],'predicted_pixels':data['predicted_mask_pixels'],'inference_wall_s':data['inference_wall_s']}))


def dynamic(root,base,every):
    import cv2
    from visual_observer import offline_mask_comparison
    ep=root/'experiment_manifest.json';exp=json.loads(ep.read_text());trials=exp['trials'];out=root/'results/vision';out.mkdir(parents=True,exist_ok=False)
    start=time.perf_counter();cpu=time.process_time();obs=observer(root,base,every);manifest={'schema':1,'scope':'offline real YOLO on newly saved dynamic observations; observation-only predictor with separately computed GT evaluation','experiment_manifest_path':'experiment_manifest.json','experiment_manifest_sha256':sha(ep),'predictor':obs.provenance,'model_load_wall_s':obs.model_load_wall_s,'prediction_cadence':'every fifth regular camera frame; extra event frames not scheduled; no reused mask is fresh','GT_prediction_input':False,'full_object_pose_estimator_available':False,'trials':[],'input_files':{},'files':{}}
    for trial in trials:
        obs.reset_tracking();raw=bound(root,trial['raw_dir']);op=raw/'observations.jsonl';public=[json.loads(line) for line in op.read_text().splitlines() if line.strip()];records=[];predictions=[];td=out/trial['trial_id'];td.mkdir();reg=0;input_hashes={str(op.relative_to(root)):sha(op)}
        for row in public:
            from deadline_guard import check,PauseRequested
            try:check(root)
            except PauseRequested as exc:
                save(td/'prediction_metrics_partial.json',records)
                save(out/'pause_checkpoint.json',{'reason':str(exc),'completed_trials':manifest['trials'],'active_trial':trial['trial_id'],'active_predictions':len(records),'no_automatic_resume':True})
                raise SystemExit(75)
            frame=int(row['frame_id']);regular=bool(row.get('regular_sample',True));scheduled=regular and reg%every==0
            if regular:reg+=1
            rgbp=bound(root,row['rgb_path']);depthp=bound(root,row['depth_path']);supportp=bound(root,row['depth_support_path']);rgb=cv2.imread(str(rgbp));depth=np.load(depthp,allow_pickle=False);support=np.load(supportp,allow_pickle=False)
            if rgb is None:raise ValueError('RGB_read_failure')
            acq=float(row['timestamp_sim']);data,mask=obs.observe(rgb[:,:,::-1].copy(),depth,row['camera_intrinsics'],frame,acq,acq,depth_support_mask=support,prediction_scheduled=scheduled)
            data.update(trial_id=trial['trial_id'],object_id=trial['object_id'],phase=row.get('phase'),regular_sample=regular,source_rgb_path=row['rgb_path'],source_depth_path=row['depth_path'],source_rgb_sha256=sha(rgbp),source_depth_sha256=sha(depthp),source_support_path=row['depth_support_path'],source_support_sha256=sha(supportp))
            for p in [rgbp,depthp,supportp]:input_hashes[str(p.relative_to(root))]=sha(p)
            if mask is not None:
                mp=td/'predicted_masks'/('%06d.npy'%frame);mp.parent.mkdir(exist_ok=True);np.save(mp,mask,allow_pickle=False);data.update(predicted_mask_path=str(mp.relative_to(root)),predicted_mask_sha256=sha(mp))
            else:data.update(predicted_mask_path=None,predicted_mask_sha256=None)
            records.append(data);predictions.append(mask)
        # Freeze prediction-only result before opening any GT file.
        save(td/'prediction_metrics.json',records)
        eval_rows=[]
        gt_dir=bound(root,trial.get('gt_dir') or trial['ground_truth_dir']);gp=gt_dir/'frames.jsonl';gts={int(d['frame_id']):d for d in (json.loads(line) for line in gp.read_text().splitlines() if line.strip())};input_hashes[str(gp.relative_to(root))]=sha(gp)
        for record,pred in zip(records,predictions):
            gt=gts[record['frame_id']];maskp=bound(root,gt['mask_path']);input_hashes[str(maskp.relative_to(root))]=sha(maskp)
            if record['prediction_scheduled'] and record['prediction_status'] in ['predicted_mask','no_detection']:
                with np.load(maskp,allow_pickle=False) as truth:ev=offline_mask_comparison(pred,truth['target_visible_mask'],truth['target_projected_mask'])
            else:ev={'mask_iou':None,'mask_precision':None,'mask_recall':None,'gt_visibility_in_frame':None,'reason':'prediction_not_scheduled_or_unavailable; no fresh segmentation evaluated'}
            ev.update(full_object_pose_error_m=None,full_object_orientation_error_rad=None,pose_error_reason='visible surface proxy has different estimand from hidden body origin; no validated full object pose')
            eval_rows.append(dict(record,evaluation=ev))
        save(td/'metrics.json',eval_rows)
        summary={'trial_id':trial['trial_id'],'object_id':trial['object_id'],'prediction_metrics_path':str((td/'prediction_metrics.json').relative_to(root)),'metrics_path':str((td/'metrics.json').relative_to(root)),'frames':len(records),'real_yolo_calls':obs.prediction_calls,'inference_failures':obs.prediction_failures,'fresh_predicted_masks':sum(r['prediction_is_fresh'] for r in records),'scheduled_no_detection':sum(r['prediction_status']=='no_detection' for r in records),'longest_visual_loss_sim_s':max((r['longest_visual_loss_sim_s'] for r in records),default=None),'inference_wall_seconds':sum(r['inference_wall_s'] or 0. for r in records),'visible_surface_pose_proxies':sum(r['pose_estimate'] is not None for r in records),'full_object_poses':0}
        manifest['trials'].append(summary);manifest['input_files'].update(input_hashes)
    manifest.update(wall_seconds=time.perf_counter()-start,cpu_seconds=time.process_time()-cpu,predictor=obs.provenance,created_at=datetime.datetime.now(datetime.timezone.utc).isoformat(),module_sha256=sha(Path(__file__).with_name('visual_observer.py')),runner_sha256=sha(__file__),hardware_connected=False,training=False)
    if not all(sha(root/p)==h for p,h in manifest['input_files'].items()):raise RuntimeError('input_mutated_during_visual_evaluation')
    manifest['input_files_unchanged']=True;manifest['files']={str(p.relative_to(root)):sha(p) for p in out.rglob('*') if p.is_file()};save(out/'manifest.json',manifest)
    print(json.dumps({'vision_trials':manifest['trials'],'wall_seconds':manifest['wall_seconds']},ensure_ascii=False))


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--base-root',type=Path,required=True);p.add_argument('--historical-probe',action='store_true');p.add_argument('--dynamic',action='store_true');p.add_argument('--predict-every',type=int,default=5);a=p.parse_args();root=a.root.resolve();base=a.base_root.resolve()
    if root==base or base not in root.parents:raise ValueError('new_version_root_must_be_inside_old_project')
    root.joinpath('logs/vision_runtime').mkdir(parents=True,exist_ok=True);os.chdir(root/'logs/vision_runtime')
    sys.path[:0]=[str(Path(__file__).parent),str(root/'project/perception'),str(root/'project/scripts')]
    # Root owner has verified storage before running. If a version-local guard is
    # provided use it, otherwise invoke unchanged base guard on its bound base.
    guard=base/'project/scripts/storage_guard.py';ns={};exec(guard.read_text(),ns);ns['verify'](base)
    from deadline_guard import check
    check(root)
    import signal
    def on_signal(signum,frame):save(root/'logs/USER_PAUSE_REQUESTED.json',{'signal':signum,'reason':'visual_worker_cooperative_pause'})
    signal.signal(signal.SIGINT,on_signal)
    if a.historical_probe:historical_probe(root,base)
    if a.dynamic:dynamic(root,base,a.predict_every)
    if not a.historical_probe and not a.dynamic:p.error('one explicit validation mode required')
if __name__=='__main__':main()
