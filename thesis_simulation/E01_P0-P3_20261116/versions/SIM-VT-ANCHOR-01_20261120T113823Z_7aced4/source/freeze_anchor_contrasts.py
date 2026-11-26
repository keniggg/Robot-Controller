"""Freeze selected bare exposures and scoped historical receipts before P1 inference."""
from functools import lru_cache
from hashlib import sha256
import argparse
import json
from pathlib import Path
import shutil


E02 = 'SIM-E02-B_20261118T082354Z_1ba6ab'
TRACK = 'SIM-VT-TRACK-01_20261119T072254Z_4f4936'
PILOT02 = 'SIM-VT-OBS-PILOT-02_20261120T104108Z_44b290'
POSITIVES = [('view_a_01',0),('view_contact_01',95)]
NEGATIVES = [0,12,24]


def read(p):
    return json.loads(p.read_bytes())


def digest(p):
    h = sha256()
    with p.open('rb') as f:
        for b in iter(lambda: f.read(1024*1024),b''):
            h.update(b)
    return h.hexdigest()


def write(path,payload):
    with path.open('x',encoding='utf-8') as f:
        json.dump(payload,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


@lru_cache(maxsize=None)
def manifest(version):
    return {line[66:].lstrip('*').removeprefix('./') if hasattr(str,'removeprefix') else line[66:].lstrip('*').lstrip('./'):line[:64]
            for line in (version/'SHA256SUMS').read_text(encoding='utf-8').splitlines() if line}


def historical_file(version,pointer):
    p=(version/pointer).resolve(strict=True)
    key=p.relative_to(version).as_posix()
    actual=digest(p)
    expected=manifest(version).get(key)
    if actual!=expected:
        raise RuntimeError(f'HISTORICAL_FILE_UNBOUND_OR_HASH_MISMATCH:{key}')
    return dict(path=str(p),sha256=actual,from_sha256sums=key)


def select_row(path,index):
    seen=[]
    with Path(path['path']).open(encoding='utf-8') as f:
        for lineno,line in enumerate(f,1):
            row=json.loads(line)
            if row['frame_id']==index:
                seen.append((lineno,row))
    if len(seen)!=1:
        raise RuntimeError(f'EXPOSURE_ID_NOT_UNIQUE:{path}:{index}')
    lineno,row=seen[0]
    return dict(**path,line=lineno),row


def main(versions, release):
    root=release.resolve()
    assert root.parent==versions
    support=root/'evidence/p1_inputs'
    e,t,p=[(versions/x).resolve(strict=True) for x in (E02,TRACK,PILOT02)]
    previous_vision=historical_file(p,'configs/observation_vision.json')
    assert digest(root/'configs/observation_vision.json')==previous_vision['sha256']
    cfg=read(root/'configs/observation_vision.json')
    e02_pipeline=historical_file(e,'results/SIM_E02_B/vision/vision_overview.json')
    e02_overview=read(Path(e02_pipeline['path']))
    historic=e02_overview['frozen_detector']
    assert all(historic[k]==value for k,value in cfg['detector_provenance'].items())
    assert historic['weight_sha256']==cfg['dependencies']['weights']['sha256']
    assert historic['wrapper_sha256']==cfg['dependencies']['detector_wrapper']['sha256']
    assert e02_overview['frozen_prior_perception_sha256']==cfg['dependencies']['detector_code']['sha256']
    base='raw/physical_attempt_002/'
    p_result=historical_file(p,base+'observation_result.json')
    p_run=read(Path(p_result['path']))
    p_summary=historical_file(p,base+'vision/vision_summary.json')
    p_runtime=read(Path(p_summary['path']))['frozen_vis_thresholds']
    assert all(p_runtime[k]==value for k,value in cfg['detector_provenance'].items())
    assert p_runtime['weight_sha256']==historic['weight_sha256'] and p_runtime['wrapper_sha256']==historic['wrapper_sha256']

    frames=[]
    for trial,frame in POSITIVES:
        fid=f'{frame:06d}'
        name=trial+'_'+fid
        raw=f'datasets/SIM_E02_B/annotations/{trial}/'
        physics=f'datasets/SIM_E02_B/physics_truth/{trial}/'
        receipt, vision=select_row(historical_file(e,f'results/SIM_E02_B/vision/{trial}_frames.jsonl'),frame)
        annotated, ann=select_row(historical_file(e,raw+'frames.jsonl'),frame)
        physics_row, state_row=select_row(historical_file(e,physics+'sampled_steps.jsonl'),frame)
        tracking, tr=select_row(historical_file(t,f'datasets/derived/tracker_approved_index/{trial}.jsonl'),frame)
        state_bank=historical_file(e,physics+'sample_states.npz')
        rgb=historical_file(e,Path(ann['rgb_path']))
        assert rgb['path']==vision['rgb_path'] and tr['accepted_detector_anchor']
        assert vision['detection_status']=='detected' and vision['prediction_scheduled'] and vision['target_prediction_agrees']
        assert vision['step']==state_row['step']==ann['step']==tr['source_step']
        assert vision['time_s']==state_row['timestamp_sim']==ann['timestamp_sim']==tr['source_time_s']
        refs=dict(rgb=rgb,depth=historical_file(e,ann['depth_path']),
                  depth_support=historical_file(e,ann['depth_support_mask']),
                  prior_prediction_mask=historical_file(e,Path(vision['prediction_mask_path'])))
        assert digest(Path(cfg['dependencies']['weights']['path']))==historic['weight_sha256']
        docs=dict(historical_vision=receipt,sensor_sources=annotated,physical_source_row=physics_row,
                  physical_state_bank=state_bank,tracking_readback=tracking)
        pose={k:state_row[k] for k in ('object_pose_gt','robot_ee_pose','qpos','qvel','ctrl')}
        pose.update(camera_pose=ann['camera_pose'],source_step=ann['step'],source_time_s=ann['timestamp_sim'],
                    source_run_id=state_row['run_id'],source_trial=trial,frame_id=frame,state_bank_index=frame)
        refs.update(visible_mask_offline=historical_file(e,ann['gt_visible_mask']))
        frames.append(dict(contrast_id=name,kind='hist_positive',source_version=E02,
            source_group_id=trial,source_group_semantics='E02-B physical trial identifier',
            run_id=state_row['run_id'],frame_id=frame,source_step=vision['step'],sim_time_s=vision['time_s'],
            historical_status='detected',historical_confidence=vision['confidence'], rgbd_intrinsics=ann['camera_intrinsics'],
            historical_bbox_xywh=vision['predicted_bbox_xywh'],historical_depth_ratio=vision['prediction_depth_valid_ratio'],
            historical_detector_visible_iou=vision['prediction_visible_iou'],history_preprocessing_tensor=None,
            historical_appearance={k:ann.get(k) for k in ('used_support_rgba','original_support_rgba')},
            assets=refs,receipts=docs,geometry_only_pose=pose))

    frame_index=historical_file(p,base+'vision/frames.jsonl')
    detector_index=historical_file(p,base+'vision/detections.jsonl')
    for frame in NEGATIVES:
        name=f'pilot02_{frame:06d}'
        raw_row,f=select_row(frame_index,frame)
        detection_row,det=select_row(detector_index,frame)
        assert f['sequence_phase']=='RUN' and f['consumer_completed'] and f['detection_scheduled']
        assert f['detection_status']==det['status']=='no_detection' and not det['frozen_accepted']
        assert det['mask'] is None and det['prediction_depth'] is None and det['scheduled']
        assert f['run_id']==det['run_id']==p_run['run_id']
        refs={label:historical_file(p,base+'vision/'+f[field]) for label,field in (
            ('rgb','rgb_path'),('depth','depth_path'),('depth_support','support_path'),('capture_state','capture_state_path'))}
        for label,k in [('rgb','rgb_sha256'),('depth','depth_sha256'),('depth_support','support_sha256'),('capture_state','capture_state_sha256')]:
            assert refs[label]['sha256']==f[k]
        frames.append(dict(contrast_id=name,kind='pilot02_negative',source_version=PILOT02,
            source_group_id=p_run['source_group_id'],source_group_semantics='archived physical run source_group_id',
            run_id=f['run_id'],frame_id=frame,source_step=f['source_step'],sim_time_s=f['source_time_s'],
            historical_status='no_detection',historical_confidence=None,rgbd_intrinsics=f['camera_intrinsics'],
            historical_bbox_xywh=None,historical_depth_ratio=None,historical_detector_visible_iou=None,
            history_preprocessing_tensor=None,assets=refs,receipts={'historical_vision':detection_row,'sensor_sources':raw_row}))

    support.mkdir()
    for f in frames:
        prefix=f['contrast_id']
        target=support/prefix
        target.mkdir()
        for label, asset in f['assets'].items():
            # Scope of portable copies: the five complete colors/depths plus original
            # support and prior model masks. Candidate geometry stays in explicit refs.
            if label in ('visible_mask_offline','capture_state'):
                continue
            src=Path(asset['path'])
            copied=target/(label+src.suffix)
            shutil.copyfile(src,copied)
            assert digest(copied)==asset['sha256']
            asset['packaged_path']=copied.relative_to(root).as_posix()
    output=root/'configs/p1_contrast_manifest.json'
    write(output,dict(schema=1,exact_frame_count=5,selection_rule='Fixed before model output. E02-B view_a_01 first accepted, view_contact_01 last accepted at 6 s; exact PILOT02 negatives 0,12,24.',
                      freeze_before_inference=True,scope='bare archival RGB-D inputs only; no newly generated truth, image transcode, render, or integration',
                      appearance_difference='E02-B selected actual inputs use a black render-only support appearance. Current PILOT02 finite worktop remains gray. This is an image-domain observation, not an attribution of missed detection.',
                      unfrozen_history_metadata='No historical preprocessing tensor or per-call raster letterbox record was stored; only reported current inference. Existing model provenance is compared as recorded.',
                      frozen_runtime={'configuration_sha256':previous_vision['sha256'],'prior_runtime':previous_vision,
                                      'e02_detector_receipt':e02_pipeline,'pilot02_detector_receipt':p_summary,
                                      'pilot02_run':p_result,'parameters':cfg['detector_provenance'],
                                      'weights':cfg['dependencies']['weights'],'wrapper':cfg['dependencies']['detector_wrapper'],
                                      'e01_perception':cfg['dependencies']['detector_code']},
                      comparisons=frames))
    print(output,digest(output))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('versions',type=Path)
    p.add_argument('release',type=Path)
    a=p.parse_args()
    main(a.versions.resolve(),a.release)
