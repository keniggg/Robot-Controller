"""Replay the sealed sensor-only stream or independently generate evaluation labels."""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys


def require(check, message):
    if not check:
        raise RuntimeError(message)


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines()]


def locked_array(root, path, sha, np):
    leaf = (root/path).resolve()
    require(root in leaf.parents and digest(leaf)==sha,'SEALED_OBSERVATION_SOURCE_DIGEST')
    return np.load(leaf,allow_pickle=False)


def load_adapter(path):
    spec = importlib.util.spec_from_file_location('obs_audit_runtime_adapter', str(path))
    m = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = m
    spec.loader.exec_module(m)
    return m


def safe_online_pointer(root,pointer):
    resolved=(root/pointer).resolve()
    require(root in resolved.parents and resolved.is_file(),'POINTER_OUTSIDE_SEALED_OBSERVATIONS')
    return resolved


def verify_mask(np, online, ref, array):
    if ref is None:
        return array is None
    if array is None:
        return False
    original=locked_array(online,ref['path'],ref['sha256'],np)
    return np.array_equal(original,array) and ref['area_px']==int(array.sum())


def reconcile(a, v, cfg, output):
    """Re-run detector on exactly the archived dispatches and feed delivered order."""
    import numpy as np
    v.use_local_caches(output)
    online=a.online.resolve()
    require(a.worker_result is not None, 'WORKER_RECEIPT_REQUIRED')
    worker=v.read(a.worker_result)
    all_frames=rows(online/'frames.jsonl')
    all_dets=rows(online/'detections.jsonl')
    dets={x['frame_id']:x for x in all_dets}
    all_tracks=rows(online/'tracking_q1.jsonl')
    tracks={(x['frame_id'],x['method']):x for x in all_tracks}
    require(len(dets)==len(all_dets) and len(tracks)==len(all_tracks),'DUPLICATE_RAW_VISUAL_ID')
    frames, excluded = [], []
    seen=set()
    for idx, frame in enumerate(all_frames):
        ident=frame['frame_uid']
        fid=frame['frame_id']
        require(fid==idx and ident not in seen and frame['sequence_phase']=='RUN'
                and frame['formal_run_exposure'] is True and frame['run_id']==worker['run_id'],
                'ARCHIVE_VISUAL_ID_MISMATCH')
        require(fid in dets and dets[fid]['frame_uid']==ident and dets[fid]['sequence_phase']=='RUN',
                'DETECTOR_VISUAL_ID_MISMATCH')
        seen.add(ident)
        if frame['consumer_completed'] is True:
            require(not excluded and not frame['frame_dropped'],'NONTERMINAL_INCOMPLETE_FRAME')
            frames.append(frame)
        else:
            excluded.append({k:frame.get(k) for k in ('frame_id','frame_uid','sequence_phase','source_step',
                              'source_time_s','detection_status','terminal_reason','published_ns','received_ns',
                              'used_ns','processing_completed_ns')})
    require(len(excluded)<=1 and len(frames)==worker['complete_visual_capture_calls'],
            'ARCHIVE_AND_WORKER_COMPLETED_EXPOSURE_COUNT_DIFFER')
    require(len(tracks)==2*len(frames) and len(dets)==len(all_frames),'ARCHIVE_COUNT_MISMATCH')
    c = v.InferenceConsumer(cfg, a.model.resolve().parents[2]) if frames else None
    checked, differences = [], []
    previous_use=-1
    for index, frame in enumerate(frames):
        fid=frame['frame_id']
        require(fid==index and frame['source_step']<=frame['delivery_step'] and
                previous_use<frame['received_ns']<=frame['used_ns'] and
                frame['published_ns']<=frame['received_ns'] and frame['used_ns']<=frame['processing_completed_ns'],
                f'OUT_OF_ORDER_ARCHIVED_DELIVERY:{fid}')
        previous_use=frame['used_ns']
        det0=dets[fid]
        rgb=safe_online_pointer(online,frame['rgb_path'])
        require(digest(rgb)==frame['rgb_sha256'], f'RGB_DIGEST_CHANGED:{fid}')
        bgr=c.cv2.imread(str(rgb),c.cv2.IMREAD_COLOR)
        depth=locked_array(online,frame['depth_path'],frame['depth_sha256'],np)
        support=locked_array(online,frame['support_path'],frame['support_sha256'],np)
        det, mask=c.infer(rgb,depth,support,frame['camera_intrinsics'],bool(frame['detection_scheduled']))
        values=('status','frozen_accepted','accepted_detector_anchor','detector','prediction_depth',
                'model_output_counts','input_sha256')
        delta=[key for key in values if det[key]!=det0[key]]
        if not verify_mask(np,online,det0['mask'],mask):
            delta.append('mask_raster')
        if delta:
            differences.append(dict(frame_id=fid,stage='frozen_yolo',fields=delta))
        fields=('run_id','frame_id','source_step','source_time_s','regular_sample',
                'camera_id','camera_numeric_id','camera_intrinsics','camera_pose','detection_scheduled',
                'delivery_step','delivery_time_s')
        meta={k:frame[k] for k in fields}
        meta.update(accepted_detector_anchor=det['accepted_detector_anchor'],prediction_valid=det['accepted_detector_anchor'])
        packet=dict(frame=meta,rgb_bgr=bgr,depth_m=depth,depth_support=support,
                    accepted_detector_mask=mask if det['accepted_detector_anchor'] else None)
        outputs=c.consume(packet)
        for method,(report,region,reject,outside) in outputs.items():
            old=tracks[(fid,method)]
            fields=[key for key,value in report.items() if key not in old or old[key]!=value]
            for name,arr in (('mask',region),('rejected_proposal',reject),
                             ('outside_support',outside if outside.any() else None)):
                if not verify_mask(np,online,old[name],arr):
                    fields.append(name)
            if fields:
                differences.append(dict(frame_id=fid,stage=method,fields=fields))
        checked.append(dict(frame_id=fid,source_step=frame['source_step'],delivery_step=frame['delivery_step'],
                            online_received_ns=frame['received_ns'],online_used_ns=frame['used_ns'],
                            yolo_scheduled=frame['detection_scheduled'], offline_status=det['status']))
    compared = bool(frames)
    status = 'NO_COMPLETED_RUN_FRAMES'
    if compared:
        status = 'PARTIAL' if differences or excluded else 'PASS'
    summary=dict(status=status,run_id=worker['run_id'],visual_frames=len(frames),
                 raw_run_frame_rows=len(all_frames),terminal_failed_frames_excluded=excluded,
                 original_termination_reason=worker['termination_reason'],
                 online_worker_receipt_sha256=digest(a.worker_result),
                 comparison_identity='Frozen Torch/Ultralytics/YOLO, V1/V2 and Q1; independent fresh process',
                 detector_dispatches=sum(x['yolo_scheduled'] for x in checked),
                 tracking_comparisons=2*len(checked),differences=differences,ordered_frames=checked,
                 delivery_scope='recorded MONOTONIC consumer order; no new online timing claimed',
                 supervision_loaded=False, new_mj_steps=0)
    v.write(output/'offline_reconciliation.json',summary)
    print(json.dumps(summary,ensure_ascii=False),flush=True)


def evaluate(a, v, cfg, output):
    """Evaluate saved states in a separate process after online outputs are sealed."""
    import cv2
    import mujoco as mj
    import numpy as np
    require(a.seal is not None and a.trace is not None,'OFFLINE_EVALUATION_REQUIRES_SEAL_AND_PHYSICAL_TRACE')
    seal=v.read(a.seal)
    require(seal['status'] in ('PASS','PARTIAL'),'OFFLINE_RECONCILIATION_NOT_FINALIZED')
    src=cfg['dependencies']['renderer']
    capture_module=v.load_frozen('obs_supervision_e02_renderer',src)
    require(digest(a.model)==cfg['model_sha256'],'OFFLINE_MODEL_HASH')
    m=mj.MjModel.from_xml_path(str(a.model))
    d=mj.MjData(m)
    render=capture_module.Capture(mj,m,d,cv2)
    from simulation_validation.appearance_support import WorktopAppearance
    appearance=WorktopAppearance(render,a.appearance_config,a.model,src['path'])
    online=a.online.resolve()
    frames=[frame for frame in rows(online/'frames.jsonl') if frame['consumer_completed'] is True]
    require(len(frames)==seal['visual_frames'],'REPLAY_AND_EVALUATION_EXPOSURE_COUNT_DIFFER')
    physical={int(x['source_step']):x for x in rows(a.trace)}
    tracks={(x['frame_id'],x['method']):x for x in rows(online/'tracking_q1.jsonl')}
    dets={x['frame_id']:x for x in rows(online/'detections.jsonl')}
    supervision=output/'supervision'
    supervision.mkdir()
    (supervision/'visible').mkdir()
    (supervision/'projected').mkdir()
    index=supervision/'frames.jsonl'
    try:
        with index.open('x',encoding='utf-8') as stream:
            for frame in frames:
                i=frame['frame_id']
                p=physical[frame['source_step']]
                require(p['simulation_time_s']==frame['source_time_s'],'TRUTH_SAMPLE_IDENTITY')
                saved=locked_array(online,frame['capture_state_path'],frame['capture_state_sha256'],np)
                mj.mj_setState(m,d,saved,mj.mjtState.mjSTATE_INTEGRATION)
                mj.mj_kinematics(m,d)
                mj.mj_comPos(m,d)
                mj.mj_camlight(m,d)
                record=frame['appearance']
                require(all(record[k]==appearance.identity[k] for k in ('config_sha256','condition_id',
                    'physical_model_sha256','visual_model_source_sha256','renderer_sha256','requested_rgba')) and
                    record['scene_worktop_rgba']==appearance.expected,'SUPERVISION_APPEARANCE_IDENTITY')
                appearance.before_render()
                rgb,depth,_,projected,visible,meta=render.capture()
                vp=supervision/'visible'/f'{i:06d}.npy'
                pp=supervision/'projected'/f'{i:06d}.npy'
                for path,array in ((vp,visible),(pp,projected)):
                    with path.open('xb') as f:
                        np.save(f,array,allow_pickle=False)
                raw_rgb=cv2.imread(str(safe_online_pointer(online,frame['rgb_path'])),cv2.IMREAD_COLOR)
                raw_depth=locked_array(online,frame['depth_path'],frame['depth_sha256'],np)
                eq_rgb=np.array_equal(cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),raw_rgb)
                eq_depth=np.array_equal(depth,raw_depth,equal_nan=True)
                score={}
                for method,ref in [('YOLO',dets[i]['mask'])]+[(m,tracks[i,m]['mask']) for m in ('V1','V2')]:
                    if ref:
                        mask=locked_array(online,ref['path'],ref['sha256'],np)
                        u=int(np.count_nonzero(mask|visible))
                        score[method]=int(np.count_nonzero(mask&visible))/u if u else None
                    else:
                        score[method]=None
                v.append(stream,dict(run_id=frame['run_id'],frame_id=i,source_step=frame['source_step'],
                    sim_time_s=frame['source_time_s'],camera_name=frame['camera_id'],**meta,
                    recorded_robot_target_contact=p['actual_robot_target_contact'],
                    recorded_active_support=p['active_support'],visible_mask=dict(path=vp.relative_to(output).as_posix(),sha256=digest(vp)),
                    projected_mask=dict(path=pp.relative_to(output).as_posix(),sha256=digest(pp)),
                    rgb_matches_online=eq_rgb,depth_matches_online=eq_depth,mask_iou=score,
                    appearance_config_sha256=appearance.identity['config_sha256'],
                    snapshot_sha256=frame['capture_state_sha256']))
    finally:
        render.close()
    summary=dict(status='SUPERVISION_GENERATED',exposures=len(frames),new_integrations=0,
                 evaluated_model=cfg['model_sha256'],reconciliation_seal_sha256=digest(a.seal),
                 appearance_config_sha256=appearance.identity['config_sha256'],
                 predictor_or_quality_gate_truth_reads=0,matched_online_rgb_frames=sum(r['rgb_matches_online'] for r in rows(index)),
                 matched_online_depth_frames=sum(r['depth_matches_online'] for r in rows(index)))
    v.write(output/'supervision_summary.json',summary)
    print(json.dumps(summary,ensure_ascii=False),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('stage',choices=('reconcile','evaluate'))
    for k in ('adapter','config','model','online'):
        p.add_argument('--'+k,type=Path,required=True)
    p.add_argument('--seal',type=Path)
    p.add_argument('--trace',type=Path)
    p.add_argument('--worker-result',type=Path)
    p.add_argument('--appearance-config',type=Path)
    a=p.parse_args()
    if a.stage=='evaluate' and a.appearance_config is None:
        p.error('evaluate requires --appearance-config')
    v=load_adapter(a.adapter)
    cfg=v.prepare_vision_runtime(a.config)
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    (reconcile if a.stage=='reconcile' else evaluate)(a,v,cfg,output)
