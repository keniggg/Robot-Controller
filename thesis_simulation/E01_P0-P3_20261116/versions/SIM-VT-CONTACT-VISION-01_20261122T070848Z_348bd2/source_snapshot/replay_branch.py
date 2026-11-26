"""Reprocess a single causally ordered branch on original pre-recorded sensor exposures."""
import argparse
from collections import deque
from contextlib import ExitStack
from hashlib import sha256
from io import BytesIO
import json
import os
from pathlib import Path
import sys
from time import monotonic_ns
from types import SimpleNamespace

RULE_SHA = 'a30ea14539ffc8809e6cb3b30f75dca08035b2af6e6dd0f3603b417a9bb70228'
METHOD_FIELDS = ('tracker_valid','detector_valid','m3_update','m3_added_pixels','q1_state','q1_reason',
                 'q2_state','q2_reason','available_for_use','current_tracker_evidence','visual_valid',
                 'is_new_observation','evidence_kind','evidence_frame_id','evidence_source_time_s',
                 'visual_observation_age_s','visual_quality_status','visual_reject_reason')
FRAME_FIELDS = ('run_id','frame_id','source_step','source_time_s','regular_sample','camera_id',
                'camera_numeric_id','camera_intrinsics','camera_pose','delivery_time_s','delivery_step')


def obj(path):
    return json.loads(path.read_bytes())


def write_json(path, data):
    with path.open('x', encoding='utf-8') as out:
        json.dump(data,out,ensure_ascii=False,allow_nan=False,indent=2)


def emit(out, data):
    print(json.dumps(data,ensure_ascii=False,separators=(',',':'),allow_nan=False),file=out)


def checked_data(base, rel, digest):
    p=(base/rel).resolve(strict=True)
    assert base in p.parents
    data=p.read_bytes()
    assert sha256(data).hexdigest()==digest, rel
    return data


def npy_digest(np, mask):
    if mask is None:
        return None
    buffer=BytesIO()
    np.save(buffer,mask,allow_pickle=False)
    return sha256(buffer.getbuffer()).hexdigest()


def save_mask(cv, root, name, arr):
    if arr is None:
        return
    p=root/name
    assert not p.exists()
    assert cv.imwrite(str(p), arr.astype('uint8')*255,[cv.IMWRITE_PNG_COMPRESSION,1])


def apply_schedule(rule, branch, row, previous, already):
    step=row['source_step']
    local=step-rule['source_step_origin']
    inside=rule['phase_start_local_step']<=local<rule['phase_end_exclusive_local_step']
    assert not inside or row['phase']==rule['phase']
    if branch=='A' or already or previous is None or not inside:
        return False
    return step-previous['source_step']>rule['age_threshold_steps']


def canonical(row):
    # All branch-dependent decisions and scientific rasters participate. Wall clocks do not.
    obj={k:v for k,v in row.items() if not k.endswith('_ns') and k!='methods'}
    obj['methods']={m:{k:v for k,v in item.items() if k not in ('m0_mask','m3_mask')}
                    for m,item in row['methods'].items()}
    return sha256(json.dumps(obj,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def replay(root, branch, prefix):
    cfg_file=root/'configs/active_schedule.json'
    assert sha256(cfg_file.read_bytes()).hexdigest()==RULE_SHA
    rule=obj(cfg_file)
    parent=Path(rule['parent']).resolve(strict=True)
    vis=parent/'raw/contact_attempt_001/vision'
    label=branch+('_prefix' if prefix else '')
    dest=root/'raw_replay'/label
    dest.mkdir()
    cfg=obj(parent/'configs/observation_vision.json')
    sys.path[:0]=[str(parent/'source/worktree'),cfg['python_user_site']]
    import mpl_toolkits
    mpl_toolkits.__path__=[str(Path(cfg['python_user_site'])/'mpl_toolkits')]+list(mpl_toolkits.__path__)
    os.environ.update(YOLO_OFFLINE='true',YOLO_AUTOINSTALL='false',YOLO_VERBOSE='false',PIP_NO_INDEX='1',
                      WANDB_MODE='disabled',HF_HUB_OFFLINE='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='2',
                      OMP_NUM_THREADS='2',NUMEXPR_NUM_THREADS='1')
    from simulation_validation import observation_pilot_vision as original
    from simulation_validation.research_contact_runtime import ContactRuntime
    original.use_local_caches(dest)
    consumer=original.InferenceConsumer(cfg,parent,parent,cfg['m3_online_dependencies'])
    cv,np=consumer.cv2,consumer.np
    sink=SimpleNamespace(np=np,vision={})
    detections, packets, results=deque(),deque(),deque()
    if not prefix:
        for directory in ('region_recovery','tracking'):
            (root/directory/branch).mkdir()
    last_anchor=None
    triggered=False
    timing=monotonic_ns
    count=0
    extra_count=0
    hasher=sha256()
    with ExitStack() as stack:
        def fopen(name,mode):
            return stack.enter_context(name.open(mode,encoding='utf-8'))
        rows=fopen(vis/'frames.jsonl','r')
        messages=fopen(vis/'detections.jsonl','r')
        divergences=fopen(dest/'scientific_hashes.jsonl','x')
        if not prefix:
            table=fopen(root/'predictions'/(branch+'.jsonl'),'x')
            detlog=fopen(dest/'detector_messages.jsonl','x')
            seeds=fopen(root/'anchor_events'/(branch+'.jsonl'),'x')
            gates=fopen(root/'quality_gates'/(branch+'.jsonl'),'x')
        support=None
        for line in rows:
            frame=json.loads(line)
            det=json.loads(next(messages))
            fid=frame['frame_id']
            uid=frame['frame_uid']
            step=frame['source_step']
            assert fid==count and det['frame_uid']==uid and step==det['source_step']==frame['delivery_step']
            assert frame['formal_run_exposure'] and frame['regular_sample'] and frame['m3_result_consumer_completed']
            orig=det['scheduled']
            assert orig==frame['detection_scheduled'] and det['input_sha256']==frame['rgb_sha256']
            trigger=apply_schedule(rule,branch,frame,last_anchor,triggered)
            triggered|=trigger
            extra=trigger and not orig
            if trigger:
                write_json(dest/'trigger.json',dict(frame_uid=uid,frame_id=fid,source_step=step,
                            phase=frame['phase'],previous_anchor=last_anchor,extra=extra,protocol_sha256=RULE_SHA))
            read_start=timing()
            rgb_bytes=checked_data(vis,frame['rgb_path'],frame['rgb_sha256'])
            rgb=cv.imdecode(np.frombuffer(rgb_bytes,dtype=np.uint8),cv.IMREAD_COLOR)
            del rgb_bytes
            depth=np.load(BytesIO(checked_data(vis,frame['depth_path'],frame['depth_sha256'])),allow_pickle=False)
            if support is None:
                support=np.load(BytesIO(checked_data(vis,frame['support_path'],frame['support_sha256'])),allow_pickle=False)
                support.setflags(write=False)
            mask=None
            original_yolo_ns=(det['inference_complete_ns']-det['inference_started_ns']) if orig else None
            extra_ns=None
            if extra:
                extra_count+=1
                # A prefix is an independent estimator replay on the same recorded detector messages.
                # The sole added inference, like all 475 historic messages, is reused only at its own exposure.
                if prefix:
                    msg=obj(root/'raw_replay/B/extra_detection.json')
                    assert msg['frame_uid']==uid and msg['input_sha256']==frame['rgb_sha256']
                    det=msg['result']
                    if msg['saved_mask'] is not None:
                        mask=np.load(BytesIO(checked_data(root,msg['saved_mask'],msg['mask_sha256'])),allow_pickle=False)
                else:
                    det,mask=consumer.infer(vis/frame['rgb_path'],depth,support,frame['camera_intrinsics'],True)
                    assert det['status'] in original.NORMAL_DETECTOR_RETURNS and det['input_sha256']==frame['rgb_sha256']
                    ref=None
                    if mask is not None:
                        ref='raw_replay/B/extra_detector_mask.npy'
                        with (root/ref).open('xb') as out:
                            np.save(out,mask,allow_pickle=False)
                    write_json(dest/'extra_detection.json',dict(frame_id=fid,frame_uid=uid,source_step=step,
                        input_sha256=frame['rgb_sha256'],result=det,saved_mask=ref,mask_sha256=npy_digest(np,mask),
                        clock='monotonic_ns in offline process; first freshly invoked detector call'))
                    extra_ns=det['inference_complete_ns']-det['inference_started_ns']
            elif det['mask'] is not None:
                ref=det['mask']
                mask=np.load(BytesIO(checked_data(vis,ref['path'],ref['sha256'])),allow_pickle=False)
            detections.append((uid,det,mask))
            received_uid,det,mask=detections.popleft()
            assert received_uid==uid
            accepted=det['accepted_detector_anchor']
            if accepted:
                assert mask is not None and det['scheduled']
                last_anchor=dict(frame_id=fid,source_step=step,source_time_s=frame['source_time_s'])
                if not prefix:
                    emit(seeds,dict(frame_uid=uid,origin='added' if extra else 'archive',**last_anchor))
            meta={k:frame[k] for k in FRAME_FIELDS}
            meta.update(detection_scheduled=det['scheduled'],accepted_detector_anchor=accepted,prediction_valid=accepted)
            packets.append(dict(frame=meta,rgb_bgr=rgb,depth_m=depth,depth_support=support,
                                accepted_detector_mask=mask if accepted else None,prediction_status=det['status']))
            outputs=consumer.consume(packets.popleft())
            public={}
            records=[]
            methods={}
            assets=[]
            for method,(data,region,_rejected,_outside,base,_layers) in outputs.items():
                public[method]=region if data['available_for_use'] else None
                m=data.copy()
                m['frame_uid']=uid
                m['available_mask']=None if public[method] is None else dict(sha256=npy_digest(np,region),area_px=int(region.sum()))
                records.append(m)
                info={k:data[k] for k in METHOD_FIELDS}
                for key,directory,value in (('m0','tracking',base),('m3','region_recovery',region)):
                    ref=f'{directory}/{branch}/{fid:06d}_{method}.png' if value is not None else None
                    info[key+'_mask']=ref
                    info[key+'_sha256_npy']=npy_digest(np,value)
                    if ref:
                        assets.append((ref,value))
                methods[method]=info
            receive_meta={**meta,'frame_uid':uid,'sequence_phase':'RUN','consumer_completed':True,
                          'Q2_end_ns':consumer.m3.times['Q2_end_ns'],'publish_ns':timing()}
            results.append((receive_meta,records,public))
            recv,recs,pub=results.popleft()
            recv['receive_ns']=timing()
            recv['consume_ns']=timing()
            taken=ContactRuntime.accept_m3_result(sink,recv,recs,pub)
            end=timing()
            assert all(taken[k]['available']==methods[k]['available_for_use'] for k in methods)
            age_s=frame['source_time_s']-last_anchor['source_time_s'] if last_anchor else None
            rec=dict(branch=branch,frame_id=fid,frame_uid=uid,source_step=step,source_time_s=frame['source_time_s'],
                     delivery_step=frame['delivery_step'],delivery_time_s=frame['delivery_time_s'],phase=frame['phase'],
                     original_scheduled=orig,extra_scheduled=extra,scheduled=det['scheduled'],schedule_trigger=trigger,
                     status=det['status'],confidence=(det.get('detector') or {}).get('confidence'),
                     accepted_detector_anchor=accepted,model_output_counts=det['model_output_counts'],anchor_age_s=age_s,
                     anchor_frame_id=last_anchor['frame_id'] if last_anchor else None,extra_inference_ns=extra_ns,
                     original_capture_started_ns=frame['capture_started_ns'],original_consume_end_ns=frame['consume_end_ns'],
                     original_inference_ns=original_yolo_ns,replay_read_start_ns=read_start,
                     replay_result_publish_ns=recv['publish_ns'],replay_receive_ns=recv['receive_ns'],
                     replay_consume_start_ns=recv['consume_ns'],replay_consume_end_ns=end,methods=methods,
                     rgb_sha256=frame['rgb_sha256'],depth_sha256=frame['depth_sha256'])
            sig=canonical(rec)
            hasher.update(bytes.fromhex(sig))
            emit(divergences,dict(frame_id=fid,sha256=sig))
            if not prefix:
                for ref,value in assets:
                    save_mask(cv,root,ref,value)
                emit(table,rec)
                emit(detlog,dict(frame_uid=uid,frame_id=fid,source_step=step,origin='extra' if extra else 'archive',
                                 status=det['status'],detector=det['detector'],prediction_depth=det['prediction_depth'],
                                 counts=det['model_output_counts'],input_sha256=det['input_sha256'],
                                 accepted=accepted,mask_sha256_npy=npy_digest(np,mask)))
                for method,(data,*_) in outputs.items():
                    emit(gates,dict(frame_id=fid,method=method,features=data['features'],
                                    q2_features=data['q2_features'],recovery_evidence=data['recovery_evidence'],
                                    q1_state=data['q1_state'],q1_reason=data['q1_reason'],q2_state=data['q2_state'],
                                    q2_reason=data['q2_reason'],transform=data['tracker_transform']))
            count+=1
            if count%100==0:
                print(label,count,flush=True)
            if prefix and step-rule['source_step_origin']>=rule['phase_end_exclusive_local_step'] and frame['phase']!=rule['phase']:
                break
        if not prefix:
            assert count==1424 and not messages.readline()
    if prefix:
        with (root/'raw_replay'/branch/'scientific_hashes.jsonl').open() as full, (dest/'scientific_hashes.jsonl').open() as before:
            for a in before:
                assert a==next(full), 'causal prefix differs'
    assert not detections and not packets and not results
    write_json(dest/'receipt.json',dict(branch=branch,pid=os.getpid(),exposures=count,extra_policy_calls=extra_count,
               new_inference_calls=extra_count if not prefix else 0,independent_truncated_prefix=prefix,
               prefix_compared_to_sealed_full=prefix,scientific_digest=hasher.hexdigest(),status='PASS',
               final_frame_id=count-1,weight_provenance=consumer.detector.provenance,
               clock='offline process MONOTONIC; result FIFO consumed by frozen ContactRuntime.accept_m3_result',
               reset_policy='new process, independent constructor, tracker/Q1/Q2/M3 and private FIFOs',
               cpu_affinity=sorted(os.sched_getaffinity(0)),source_version=parent.name,
               protocol_sha256=RULE_SHA,simulation_steps=0,physical_trials=0))
    print(label,count,'PASS',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--branch',choices=('A','B'),required=True)
    parser.add_argument('--prefix',action='store_true')
    a=parser.parse_args()
    replay(a.root.resolve(strict=True),a.branch,a.prefix)
