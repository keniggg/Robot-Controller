"""Zero-step candidate sensor preview and separately run offline identity scoring."""
import argparse
import hashlib
import json
import os
from pathlib import Path


def ensure(condition, label):
    if not condition:
        raise RuntimeError(label)


def read(path):
    return json.loads(path.read_bytes())


def jsonl(path):
    return [json.loads(row) for row in path.read_bytes().splitlines() if row.strip()]


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


def write(p,x):
    with p.open('x',encoding='utf-8') as f:
        json.dump(x,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def bound(base, path, expected):
    p=(base/path).resolve(strict=True)
    ensure(base in p.parents and sha(p)==expected,'CANDIDATE_ASSET_HASH_MISMATCH:'+str(path))
    return p


def candidate_state(a, cfg):
    data=read(a.snapshot)
    step=data['source_step']
    time=data['simulation_time_s']
    ensure(sha(a.model)==cfg['model_sha256']==data['model_sha256'] and
        len(data['state'])==146 and step==228 and time==0.45600000000000035,
        'CANDIDATE_{MODEL_STATE_OR_CLOCK}_MISMATCH')
    ensure(data['ctrl'][-2:]==[-.025,.025],'CANDIDATE_CHANGED_FINGER_REFERENCE')
    return data


def preview(a, v, cfg, out):
    import mujoco as mj
    data=candidate_state(a,cfg)
    geom=read(a.geometry)
    ensure(geom['status'] in ('PASS','CANDIDATE_GEOMETRY_PASS','NATIVE_CANDIDATE_GEOMETRY_PASS'),
           'P2_CANDIDATE_NATIVE_GEOMETRY_NOT_PASSED')
    ident=a.candidate_id
    sensor=v.ObservationVision(out,'ANCHOR-01_'+ident+'_static_preview',a.model,a.config,mj)
    sensor.sequence_phase='STANDALONE_PREVIEW'
    try:
        result=sensor.capture(data['state'],data['source_step'],data['simulation_time_s'],'candidate_preview')
    finally:
        summary=sensor.close()
    ensure(summary['frame_count']==summary['frames_used']==1 and summary['yolo_scheduled']==1 and
           summary['inference_error_count']==0 and result['formal_run_exposure'] is False,
           'P2_PREVIEW_RUNTIME_OR_DELIVERY_ERROR')
    write(out/'candidate_preview_receipt.json',dict(status='CANDIDATE_PREVIEW_COMPLETE',candidate_id=ident,
        source_state_sha256=sha(a.snapshot),geometry_receipt_sha256=sha(a.geometry),
        model_sha256=cfg['model_sha256'], frame_id=result['frame_id'],frame_uid=result['frame_uid'],
        exposure_kind='zero-step diagnostic static preview',new_mj_steps=0,ctrl_write_calls=0,
        frozen_inference_status=result['detection_status'],accepted_prediction=bool(result['accepted_detector_anchor']),
        rgb_sha256=result['rgb_sha256'],depth_sha256=result['depth_sha256'],previews_count_as_run_exposures=False))


def score(a,v,cfg,out):
    import cv2
    import mujoco as mj
    import numpy as np

    data=candidate_state(a,cfg)
    preview_dir=a.preview_dir.resolve()
    proof=read(preview_dir/'candidate_preview_receipt.json')
    iso=read(preview_dir/'isolation_result.json')
    ensure(proof['status']=='CANDIDATE_PREVIEW_COMPLETE' and iso['passed'] and
           proof['candidate_id']==a.candidate_id and proof['source_state_sha256']==sha(a.snapshot) and
           proof['geometry_receipt_sha256']==sha(a.geometry),'CANDIDATE_PREVIEW_PROOF_MISMATCH')
    files=preview_dir/'vision'
    frame,=jsonl(files/'frames.jsonl')
    prediction,=jsonl(files/'detections.jsonl')
    ensure(frame['frame_id']==prediction['frame_id']==proof['frame_id'] and
           frame['detection_status']==proof['frozen_inference_status'],'CANDIDATE_PREDICTION_RECEIPT_MISMATCH')
    ref=cfg['dependencies']['renderer']
    rendering=v.load_frozen('anchor01_offline_render',ref)
    m=mj.MjModel.from_xml_path(str(a.model))
    d=mj.MjData(m)
    captured=np.load(bound(files,frame['capture_state_path'],frame['capture_state_sha256']),allow_pickle=False)
    ensure(captured.tobytes()==np.asarray(data['state'],dtype=np.float64).tobytes(),'CANDIDATE_EXPOSURE_STATE_DIFFERS')
    mj.mj_setState(m,d,captured,mj.mjtState.mjSTATE_INTEGRATION)
    mj.mj_kinematics(m,d)
    mj.mj_comPos(m,d)
    mj.mj_camlight(m,d)
    camera=rendering.Capture(mj,m,d,cv2)
    try:
        rgb,depth,_,projected,visible,meta=camera.capture()
    finally:
        camera.close()
    rgb0=cv2.imread(str(bound(files,frame['rgb_path'],frame['rgb_sha256'])),cv2.IMREAD_COLOR)
    depth0=np.load(bound(files,frame['depth_path'],frame['depth_sha256']),allow_pickle=False)
    same_rgb=np.array_equal(rgb[:,:,::-1],rgb0)
    same_depth=np.array_equal(depth,depth0,equal_nan=True)
    ensure(same_rgb and same_depth,'CANDIDATE_OFFLINE_SUPERVISION_COLOR_DEPTH_MISMATCH')
    for filename,mask in [('visible_carton.npy',visible),('projected_carton.npy',projected)]:
        with (out/filename).open('xb') as stream:
            np.save(stream,mask,allow_pickle=False)
    mask_ref=prediction['mask']
    iou=intersection=union=None
    if mask_ref is not None:
        actual=np.load(bound(files,mask_ref['path'],mask_ref['sha256']),allow_pickle=False)
        intersection=int((actual & visible).sum())
        union=int((actual | visible).sum())
        iou=intersection/union if union else None
    passed=bool(prediction['accepted_detector_anchor'] and
        prediction['status']=='qualified_anchor' and iou is not None and iou>=.50)
    receipt=dict(status='CANDIDATE_QUALIFIED' if passed else 'CANDIDATE_NOT_QUALIFIED',
        candidate_id=a.candidate_id,preview_sha256=sha(preview_dir/'candidate_preview_receipt.json'),
        native_geometry_sha256=sha(a.geometry),candidate_state_sha256=sha(a.snapshot),
        source_step=data['source_step'],simulation_time_s=data['simulation_time_s'],
        model_sha256=cfg['model_sha256'],frozen_detection_status=prediction['status'],
        detection=prediction['detector'],prediction_depth=prediction['prediction_depth'],
        visible_carton_px=int(visible.sum()),projected_carton_px=int(projected.sum()),
        mask_iou=iou,intersection_px=intersection,union_px=union,diagnostic_threshold_iou=.50,
        raw_rgb_hash=frame['rgb_sha256'],raw_depth_hash=frame['depth_sha256'],
        offline_rgb_reproduced=bool(same_rgb),offline_depth_reproduced=bool(same_depth),
        visible_mask_sha256=sha(out/'visible_carton.npy'),
        supervision_before_prediction=False,new_mj_steps=0,ctrl_write_calls=0,
        candidate_evidence_scope='development screen, isolated diagnosis only')
    write(out/'candidate_qualification.json',receipt)
    print(json.dumps(receipt,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('phase',choices=('preview','score'))
    for key in ('config','model','snapshot','geometry'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--candidate-id',required=True)
    p.add_argument('--preview-dir',type=Path)
    a=p.parse_args()
    from simulation_validation import observation_pilot_vision as v
    cfg=v.prepare_vision_runtime(a.config)
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True)
    (preview if a.phase=='preview' else score)(a,v,cfg,out)
