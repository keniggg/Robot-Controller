"""Score sealed M0/M3 online CONTACT outputs with separate visible supervision."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
from statistics import median

import numpy as np

from score_contact_coobs import (
    active_contacts, contact_event, digest, duration, longest_consecutive, physics_rows,
    read, require, rows, save, side, table,
)

METHODS = ('V1', 'V2')
ARMS = ('M0', 'M3')
SEAL = 'audit/online_prediction_seal.json'
RAW_PACKAGE_SEAL = 'audit/online_trial_prediction_seal.json'
STATES = {'VALID', 'REJECTED', 'UNKNOWN', 'UNCERTAIN'}
CLOCKS = ('capture_start_ns', 'capture_end_ns', 'detector_start_ns', 'detector_end_ns',
          'tracker_start_ns', 'tracker_end_ns', 'M3_start_ns', 'M3_end_ns',
          'Q1_start_ns', 'Q1_end_ns', 'Q2_start_ns', 'Q2_end_ns',
          'publish_ns', 'receive_ns', 'consume_ns', 'consume_end_ns')
DURATIONS = {
    'capture_ms': ('capture_start_ns', 'capture_end_ns'),
    'detector_ms': ('detector_start_ns', 'detector_end_ns'),
    'tracker_ms': ('tracker_start_ns', 'tracker_end_ns'),
    'm3_ms': ('M3_start_ns', 'M3_end_ns'),
    'q1_ms': ('Q1_start_ns', 'Q1_end_ns'),
    'q2_ms': ('Q2_start_ns', 'Q2_end_ns'),
    'capture_to_publish_ms': ('capture_start_ns', 'publish_ns'),
    'publish_to_receive_ms': ('publish_ns', 'receive_ns'),
    'receive_to_consume_ms': ('receive_ns', 'consume_ns'),
    'publish_to_consume_ms': ('publish_ns', 'consume_ns'),
    'capture_to_consume_ms': ('capture_start_ns', 'consume_ns'),
    'consume_wall_ms': ('consume_ns', 'consume_end_ns'),
    'capture_to_consume_end_ms': ('capture_start_ns', 'consume_end_ns'),
}


def ref(root, path):
    return {'path': path.relative_to(root).as_posix(), 'sha256': digest(path)}


def pinned(root, record):
    path = (root/record['path']).resolve(strict=True)
    require(root in path.parents and path.is_file() and digest(path) == record['sha256'],
            f'Changed or external sealed input: {path.name}')
    return path


def seal_predictions(root, trial):
    require(not (root/SEAL).exists(), 'Prediction seal already exists')
    outer = ref(root,root/RAW_PACKAGE_SEAL)
    iso = read(trial/'isolation_result.json')
    require(iso['sandbox']['private_namespace_verified'] and not any(
            iso.get(k) for k in ('source_changed','import_violations','boundary_attempts')), 'Physical isolation unverified')
    raw = trial/'vision'
    needed = ['isolation_result.json','observation_result.json','trajectory.jsonl',
              'vision/frames.jsonl','vision/tracking_q1.jsonl','vision/detections.jsonl','vision/result_delivery.jsonl',
              'vision/next_integration.jsonl',
              'tactile/abstract_deliveries.jsonl','decisions/coobservation_candidate.jsonl']
    optional = ['vision/clock_events.jsonl','tactile/abstract_samples.jsonl',
                'decisions/stop_receipts.jsonl','decisions/stop_summary.json','tactile/r0_decisions.jsonl']
    records = {n: ref(root,trial/n) for n in needed+optional if (trial/n).is_file()}
    require(set(needed) <= records.keys(),'Missing online prediction, physics, or tactile stream')
    worker = read(trial/'observation_result.json')
    frames = rows(raw/'frames.jsonl')
    predictions = rows(raw/'tracking_q1.jsonl')
    require(len({r['frame_uid'] for r in frames})==len(frames) and
            len({(r['frame_uid'],r['method']) for r in predictions})==len(predictions),
            'Duplicate online exposure or prediction identity')
    require(sum(f['consumer_completed'] for f in frames)==worker['complete_visual_capture_calls'],
            'Worker exposure receipt changed')
    require(all(r['run_id']==worker['run_id'] and r['sequence_phase']=='RUN'
                for r in frames+predictions),'Preflight or other rollout mixed into formal logs')
    save(root/SEAL,dict(status='ONLINE_STREAMS_SEALED_BEFORE_OFFLINE_SUPERVISION', trial=trial.relative_to(root).as_posix(),
        records=records, formal_exposures=len(frames), method_rows=len(predictions),
        fully_processed_exposures=sum(r['consumer_completed'] for r in frames),
        supervision_read=False, prediction_assets_bound_by_online_sha=True, whole_raw_trial_seal=outer))


def binary(folder, record):
    if not record:
        return None
    x=np.load(pinned(folder,record), allow_pickle=False)
    require(x.ndim==2 and x.dtype in (np.dtype('bool'),np.dtype('uint8')), 'Unexpected binary raster')
    return x.astype(bool,copy=False)


def score(prediction, truth):
    if prediction is None or truth is None:
        return dict(iou=None,tp_px=None,fp_px=None,fn_px=None)
    require(prediction.shape==truth.shape, 'Prediction and supervision have different pixel geometry')
    tp=int(np.count_nonzero(prediction & truth))
    fp=int(np.count_nonzero(prediction & ~truth))
    fn=int(np.count_nonzero(~prediction & truth))
    return dict(iou=tp/(tp+fp+fn) if tp+fp+fn else None,tp_px=tp,fp_px=fp,fn_px=fn)


def clocks(frame):
    stamps={key:frame.get(key) for key in CLOCKS}
    present=all(type(stamps[n]) is int and stamps[n]>0 for n in
       ('capture_start_ns','capture_end_ns','tracker_start_ns','tracker_end_ns',
        'Q1_start_ns','Q1_end_ns','Q2_start_ns','Q2_end_ns','publish_ns','receive_ns','consume_ns','consume_end_ns'))
    if present:
        compare = [stamps[n] for n in CLOCKS if stamps[n] is not None]
        require(compare==sorted(compare),'Captured input or M3 result wall clock out of order')
        for start,end in DURATIONS.values():
            a,b=stamps[start],stamps[end]
            require((a is None and b is None) or (type(a) is int and type(b) is int and a<=b),
                    f'Stage wall clock out of order: {start}')
            if a is not None:
                require(stamps['capture_start_ns']<=a<=b<=stamps['consume_end_ns'],'Stage clock outside its exposure')
        require(stamps['Q1_end_ns']<=stamps['publish_ns'] and stamps['Q2_end_ns']<=stamps['publish_ns'],
                'A frozen quality gate ended after result publication')
        if stamps['M3_end_ns'] is not None:
            require(stamps['M3_end_ns']<=stamps['publish_ns'], 'Recovery ended after result publication')
    result = {name: (stamps[b]-stamps[a])/1e6 if present and stamps[a] is not None else None
              for name,(a,b) in DURATIONS.items()}
    return {**stamps,**result,'postgate_clock_verified':present}


def stats(values):
    v=sorted(x for x in values if x is not None)
    if not v:
        return dict(count=0,min=None,mean=None,p50=None,p95=None,p99=None,max=None)
    def percentile(q):
        rank=q*(len(v)-1)
        lo=int(rank)
        return v[lo]+(v[min(lo+1,len(v)-1)]-v[lo])*(rank-lo)
    return dict(count=len(v),min=v[0],mean=sum(v)/len(v),p50=median(v),p95=percentile(.95),p99=percentile(.99),max=v[-1])


def near(left,right):
    return abs(left-right)<1e-10


def tactile_available(reported, records, boundary, decision):
    if not reported.get('usable'):
        return None
    check=records[reported['sample_id']]
    require(reported['sample_step']==check['source_step'] and reported['delivery_step']==check['delivery_step']
            and check['source_step']<=check['delivery_step']<=boundary['source_step']
            and check['source_time_s']<=check['delivery_time_s']<=boundary['simulation_time_s']
            and check['receive_monotonic_ns']<=decision['monotonic_ns'],'Invalid tactile source/delivery/receive')
    age=round(boundary['simulation_time_s']-check['source_time_s'],12)
    require(0.<=age<=.040,'Expired tactile packet consumed as current')
    nonzero=check['response_class']=='valid_nonzero'
    require(reported['valid_nonzero']==nonzero, 'Actual tactile output and delivery classification differ')
    return check if nonzero else None


def trial_rows(root,trial,supervision):
    seal=read(root/SEAL)
    require(seal['status']=='ONLINE_STREAMS_SEALED_BEFORE_OFFLINE_SUPERVISION' and
            seal['trial']==trial.relative_to(root).as_posix(), 'Independent scoring requires the same sealed formal run')
    pinned(root,seal['whole_raw_trial_seal'])
    paths={n:pinned(root,r) for n,r in seal['records'].items()}
    visibility=read(supervision.parent/'visibility_summary.json') if supervision else None
    if visibility:
        require(visibility['status']=='ISOLATED_TRUTH_SEALED' and
                visibility['prediction_stream_sha256']==seal['records']['vision/tracking_q1.jsonl']['sha256']
                and pinned(root,visibility['index'])==supervision,
                'Independent raster supervision was sealed for another prediction stream')
    truth_items=rows(supervision) if supervision else []
    exposures=rows(paths['vision/frames.jsonl'])
    precision=rows(paths['vision/tracking_q1.jsonl'])
    delivery_rows=rows(paths['vision/result_delivery.jsonl'])
    next_step_rows=rows(paths['vision/next_integration.jsonl'])
    next_steps={r['frame_uid']:r for r in next_step_rows}
    require(len(next_steps)==len(next_step_rows),'Duplicate next-integration timestamp')
    result_delivery={r['frame_uid']:r for r in delivery_rows}
    require(len(result_delivery)==len(delivery_rows),'Duplicate actual result delivery')
    prd={(x['frame_uid'],x['method']):x for x in precision}
    truth={r['frame_uid']:r for r in truth_items}
    detector_rows=rows(paths['vision/detections.jsonl'])
    detections={r['frame_uid']:r for r in detector_rows}
    physics=list(physics_rows(paths['trajectory.jsonl']))
    decisions=rows(paths['decisions/coobservation_candidate.jsonl'])
    touch=rows(paths['tactile/abstract_deliveries.jsonl'])
    source_steps={r['source_step']:r for r in physics}
    worker=read(paths['observation_result.json'])
    worker_pid=worker['execution_pid']
    roster={r['frame_uid']:r for r in exposures}
    require(len(detections)==len(detector_rows) and set(roster)<=set(detections)
            and set(next_steps)<=set(roster) and all(k[0] in roster for k in prd)
            and set(truth)<=set(roster), 'Exposure, detector, tracking, integration or truth roster mismatch')
    extra_receipts=(set(detections)|set(result_delivery))-set(roster)
    if extra_receipts:
        require(worker.get('runtime_exception') and len(extra_receipts)==1
                and extra_receipts<=set(detections),
                'Orphan receipt outside a terminal partial exposure')
        last_uid,=extra_receipts
        trail=[r[last_uid] for r in (detections,result_delivery) if last_uid in r]
        require(all(r['run_id']==worker['run_id'] and r['sequence_phase']=='RUN'
                    and r['frame_id']==len(exposures) and r['source_step']==worker['terminal_source_step']
                    for r in trail), 'Orphan receipt is not the next unsealed terminal capture')
    require(len(prd)==len(precision) and len(truth)==len(truth_items) and
            len(source_steps)==len(physics) and len({r['source_step'] for r in decisions})==len(decisions) and
            len({r['sample_id'] for r in touch})==len(touch),'Duplicate source binding')
    exposure_table=[]
    match={}
    latency=[]
    unavailable_without_mask=Counter()
    positives=Counter()
    for frame in exposures:
        uid=frame['frame_uid']
        source=frame['source_step']
        contact=side(source_steps.get(source,{}))
        mode='detector_scheduled' if frame['detection_scheduled'] else 'tracking_only'
        stamps=clocks(frame)
        delivered=result_delivery.get(uid)
        is_complete=bool(frame.get('m3_result_consumer_completed'))
        require(is_complete == bool(delivered), 'Formal frame result delivery or completion roster differs')
        if is_complete:
            require(stamps['postgate_clock_verified'] and frame['consumer_completed'] and
                    delivered['consumer']=='ContactRuntime.accept_m3_result' and delivered['sequence_phase']=='RUN' and
                    delivered['frame_id']==frame['frame_id'] and delivered['source_step']==source and
                    delivered['delivery_step']==frame['delivery_step'] and delivered['run_id']==frame['run_id'] and
                    all(stamps[k]==delivered[k] for k in ('publish_ns','receive_ns','consume_ns','consume_end_ns')),
                    'Actual consumer result receipt differed from capture records')
        advance=next_steps.get(uid)
        if is_complete:
            require(advance is not None and all(advance[k]==frame[k] for k in ('run_id','frame_id','source_step','delivery_step')) and
                    advance['consume_end_ns']==stamps['consume_end_ns'] and advance['pid']==worker_pid and
                    advance['clock_domain']==delivered['clock_domain'],
                    'Next physical integration does not match the recorded exposure and consumer')
            start=advance.get('next_integration_start_ns')
            if start is None:
                require(advance.get('next_integration_step') is None and source==physics[-1]['source_step']
                        and advance.get('status') in ('NO_LATER_STEP_GUARD_STOP','NO_LATER_STEP_RUN_TERMINATED'),
                        'Missing next integration on a non-terminal completed exposure')
            else:
                step_returned=advance.get('status')=='STARTED_AND_RETURNED'
                step_raised=advance.get('status')=='STARTED_STEP_RAISED'
                successor=source+1 in source_steps
                terminal_before_trace=(worker.get('runtime_exception')
                    and source==physics[-1]['source_step'] and worker['terminal_source_step']==source+1
                    and worker['new_mj_steps']==worker['real_mj_step_calls'])
                recorded_outcome=(step_returned and (successor or terminal_before_trace)) or (
                    step_raised and source==physics[-1]['source_step']
                    and worker['terminal_source_step']==source
                    and worker['real_mj_step_calls']==worker['new_mj_steps']+1)
                require(type(start) is int and start>=stamps['consume_end_ns'] and
                        advance['next_integration_step']==source+1 and recorded_outcome,
                        'Online consumption did not precede the next recorded physical integration')
        else:
            require(advance is None,'Next integration associated with an incomplete result')
        next_start=advance.get('next_integration_start_ns') if advance else None
        clock_values=dict(next_integration_start_ns=next_start,
            next_integration_step=(advance or {}).get('next_integration_step'),
            consumer_to_integration_ms=(next_start-stamps['consume_end_ns'])/1e6 if next_start is not None else None,
            next_integration_status=(advance or {}).get('status'),
            next_integration_has_successor_trace=source+1 in source_steps if next_start is not None else None)
        latency.append(dict(frame_uid=uid,frame_id=frame['frame_id'],source_step=source,
            group=mode,phase=frame['phase'],delivery_step=frame['delivery_step'],
            source_time_s=frame['source_time_s'],delivery_time_s=frame['delivery_time_s'],
            age_at_delivery_sim_s=frame.get('observation_age_at_delivery_sim_s'),**clock_values,**stamps))
        detector=detections[uid]
        require(all(detector[k]==frame[k] for k in ('run_id','sequence_phase','frame_id','source_step'))
                and detector['status']==frame['detection_status'] and detector['scheduled']==frame['detection_scheduled']
                and detector['accepted_detector_anchor']==frame['accepted_detector_anchor'],
                'Detector result is not bound to the archive exposure')
        vr=truth.get(uid)
        valid_truth=bool(vr and vr['valid'] and vr['rgb_matches_online'] and vr['depth_matches_online'])
        if valid_truth:
            require(vr['source_step']==source and vr['snapshot_sha256']==frame['capture_state_sha256'],
                    'Supervision used a different exposure state')
        gt=binary(root,vr['visible_mask']) if valid_truth else None
        for method in METHODS:
            atrack=prd.get((uid,method))
            pred=atrack or {}
            require(not frame['consumer_completed'] or atrack is not None, 'Completed frame has missing method row')
            if atrack:
                require(source==pred['source_step'] and frame['frame_id']==pred['frame_id'],
                        'Prediction exposure identity mismatch')
            sh=pred.get('m0_shadow') or {}
            m0_ref=pred.get('base_mask')
            m3_ref=pred.get('mask')
            m0=binary(trial/'vision',m0_ref)
            m3=binary(trial/'vision',m3_ref)
            if m0 is not None and m3 is not None:
                require(m0.shape==m3.shape and not np.any(m0 & ~m3), 'M3 unexpectedly removed base pixels')
                added=m3 & ~m0
                aset=int(added.sum())
                atp=int(np.count_nonzero(added & gt)) if gt is not None else None
                afp=aset-atp if atp is not None else None
            else:
                aset=atp=afp=None
            q1,q2=pred.get('q1_state'),pred.get('q2_state')
            if is_complete:
                taken=delivered['methods'][method]
                exported=pred.get('available_mask')
                confirmed=taken['consumed_mask']
                require(taken['available']==bool(exported)==bool(confirmed) and
                        taken['q1_state']==q1 and taken['q2_state']==q2 and
                        (not confirmed or all(confirmed[k]==exported[k] for k in ('sha256','area_px'))),
                        'Actual consumed M3 raster or gate identity differed from published output')
            if atrack:
                require(q1 in STATES and q2 in STATES, 'Unknown frozen quality state')
                if q1!='VALID' or q2!='VALID':
                    require(pred.get('available_mask') is None,'Unqualified candidate was offered to live consumer')
                    unavailable_without_mask[method]+=1
            updated=bool(pred.get('m3_update'))
            fresh=bool(pred.get('evidence_kind')=='tracker' and pred.get('tracker_valid') and
                    pred.get('visual_valid') and pred.get('is_new_observation') and
                    pred.get('evidence_frame_id')==frame['frame_id'] and
                    pred.get('evidence_source_step')==source and
                    pred.get('evidence_delivery_step')==frame.get('delivery_step') and
                    not frame['accepted_detector_anchor'] and m0_ref)
            if updated:
                require(fresh,'Recovery updated stale or detector-frame evidence')
            if frame['accepted_detector_anchor'] and aset is not None:
                require(aset==0,'A newly accepted detector anchor was expanded')
            detector_missed=bool(frame['detection_scheduled'] and not frame['accepted_detector_anchor'] and
                                    frame.get('detection_status')=='no_detection')
            if updated and aset and detector_missed:
                positives[method]+=1
            entry=dict(run_id=frame['run_id'],method=method,frame_id=frame['frame_id'],frame_uid=uid,
                source_step=source,source_time_s=frame['source_time_s'],delivery_step=frame['delivery_step'],
                delivery_time_s=frame['delivery_time_s'],phase=frame['phase'],contact_mode_at_exposure=contact,
                active_contact_at_exposure=bool(contact),detector_scheduled=frame['detection_scheduled'],
                detector_status=frame['detection_status'],accepted_detector_anchor=frame['accepted_detector_anchor'],
                detector_mask_path=(detector.get('mask') or {}).get('path'),
                actual_tracker_current=fresh,m3_update=updated,detector_missed_with_m3=updated and detector_missed,
                detector_missed_with_positive_added_m3=bool(updated and aset and detector_missed),
                m0_candidate_present=m0_ref is not None,m3_candidate_present=m3_ref is not None,
                m0_available_for_use=bool(sh.get('available_for_use')),postgate_result_receipt_verified=is_complete,
                m3_available_mask_sha256=(pred.get('available_mask') or {}).get('sha256'),
                m0_mask_path=(m0_ref or {}).get('path'),m0_mask_sha256=(m0_ref or {}).get('sha256'),
                m3_mask_path=(m3_ref or {}).get('path'),m3_mask_sha256=(m3_ref or {}).get('sha256'),
                support_path=(pred.get('m3_support') or {}).get('path'),support_sha256=(pred.get('m3_support') or {}).get('sha256'),
                m0_q1_state=sh.get('q1_state'),m0_q2_state=sh.get('q2_state'),m0_q1_reason=sh.get('q1_reason'),
                m0_q2_reason=sh.get('q2_reason'),m3_q1_state=q1,m3_q2_state=q2,
                m3_q1_reason=pred.get('q1_reason'),m3_q2_reason=pred.get('q2_reason'),
                evidence_kind=pred.get('evidence_kind'),anchor_frame_id=pred.get('last_detector_frame_id'),
                truth_available=valid_truth,visibility_mask_path=(vr['visible_mask']['path'] if valid_truth else None),
                visibility_mask_sha256=(vr['visible_mask']['sha256'] if valid_truth else None),
                full_projection_ratio=vr.get('fov_coverage_ratio') if valid_truth else None,
                full_projection_area_px=vr.get('full_projection_area_px') if valid_truth else None,
                projected_area_in_image_px=vr.get('projected_area_px') if valid_truth else None,
                visible_truth_area_px=vr.get('visible_area_px') if valid_truth else None,
                fov_truncated=vr.get('fov_truncated') if valid_truth else None,
                fov_method=vr.get('fov_method') if valid_truth else None,
                camera_pose=vr.get('camera_pose') if valid_truth else frame.get('camera_pose'),
                pixel_convention=(vr.get('camera_intrinsics') or {}).get('pixel_convention') if valid_truth else
                    (frame.get('camera_intrinsics') or {}).get('pixel_convention'),
                R3=None,added_px=aset,added_correct_px=atp,added_error_px=afp,
                raw_rgb_path=frame.get('rgb_path'),raw_rgb_sha256=frame.get('rgb_sha256'),
                raw_depth_path=frame.get('depth_path'),raw_depth_sha256=frame.get('depth_sha256'),
                **stamps,**{f'{arm}_{key}':val for arm,msk in (('m0',m0),('m3',m3))
                            for key,val in score(msk,gt).items()})
            exposure_table.append(entry)
            match[uid,method]=entry
    return (paths,physics,source_steps,decisions,touch,exposures,exposure_table,match,latency,
            dict(unavailable_without_mask),dict(positives))


def summarize_coobs(physics,decisions,touch,match):
    by_decision={d['source_step']:d for d in decisions}
    packets={r['sample_id']:r for r in touch}
    decision_table=[]
    tracks=defaultdict(list)
    for idx,raw in enumerate(physics):
        step=raw['source_step']
        t=raw['simulation_time_s']
        dt=duration(raw,physics[idx+1] if idx+1<len(physics) else None)
        dec=by_decision.get(step)
        if not dec:
            continue
        require(dec['no_truth_as_online_input'] is True and near(dec['simulation_time_s'],t),'Mismatched decision boundary')
        tactile=tactile_available(dec['sensed_tactile'],packets,raw,dec)
        mode=side(raw)
        for method in METHODS:
            v=dec['visual'].get(method)
            if not v:
                continue
            uid=v['frame_uid']
            pr=match[uid,method]
            age=round(t-pr['source_time_s'],12)
            available=bool(v['available'] and v['causally_available'] and tactile)
            called=method in dec['online_candidate_methods']
            require(called==available, 'Published candidate use and decision role mismatch')
            if v['causally_available']:
                consumed = v.get('consume_ns')
                if consumed is None:
                    consumed = v.get('result_consumed_ns')
                require(pr['postgate_result_receipt_verified'] and pr['consume_end_ns']<=dec['monotonic_ns'] and
                         (consumed is None or consumed==pr['consume_ns']) and
                         pr['source_step']==v['source_step'] and pr['delivery_step']==v['delivery_step']
                         and pr['source_step']<=pr['delivery_step']<=step and
                         near(pr['source_time_s'],v['sample_sim_s']) and
                         near(pr['delivery_time_s'],v['delivery_sim_s']) and
                         pr['source_time_s']<=pr['delivery_time_s']<=t and 0.<=age<=.20,
                        'Postgate result consumed before publication, from foreign exposure, or too old')
                require(v['q1_state']==pr['m3_q1_state']=='VALID' and
                        v['q2_state']==pr['m3_q2_state']=='VALID' and pr['m3_available_mask_sha256'] is not None,
                        'Candidate use without VALID Q1/Q2 or a published raster')
                actual=(v.get('consumed_mask') or {}).get('sha256')
                require(actual==pr['m3_available_mask_sha256'] and
                        v['publish_ns']==pr['publish_ns'] and v['receive_ns']==pr['receive_ns'],
                        'Consumed raster or receipt clocks differ')
            for arm in ARMS:
                prefix=arm.lower()
                online=called if arm=='M3' else bool(tactile and pr['postgate_clock_verified'] and 0.<=age<=.20 and
                   pr['source_step']<=pr['delivery_step']<=step and
                   pr['delivery_time_s']<=t and pr['consume_end_ns']<=dec['monotonic_ns'] and
                   pr['m0_q1_state']==pr['m0_q2_state']=='VALID' and pr['m0_available_for_use'] and pr['m0_candidate_present'])
                qualified=bool(online and mode and pr['active_contact_at_exposure'] and
                               pr[f'{prefix}_iou'] is not None and pr[f'{prefix}_iou']>=.50)
                # The next physical boundary is the maximum hold. Earlier vision or tactile expiry shortens it.
                used_time=max(0.,min(dt,pr['source_time_s']+.200-t,tactile['source_time_s']+.040-t)) if online else 0.
                item=dict(method=method,arm=arm,
                    stream_role='actual_published_consumed' if arm=='M3' else 'same_exposure_shadow_only',
                    step=step,decision_sim_time_s=t,decision_monotonic_ns=dec['monotonic_ns'],left_hold_s=used_time,
                    frame_uid=uid,frame_id=pr['frame_id'],frame_step=pr['source_step'],frame_delivery_step=pr['delivery_step'],
                    sample_sim_time_s=pr['source_time_s'],age_sim_s=age,tactile_id=tactile['sample_id'] if tactile else None,
                    tactile_source_step=tactile['source_step'] if tactile else None,
                    tactile_delivery_step=tactile['delivery_step'] if tactile else None,
                    tactile_source_time_s=tactile['source_time_s'] if tactile else None,
                    tactile_delivery_time_s=tactile['delivery_time_s'] if tactile else None,
                    tactile_left=tactile['left'] if tactile else None,tactile_right=tactile['right'] if tactile else None,
                    contact_mode_at_decision=mode,contact_mode_at_exposure=pr['contact_mode_at_exposure'],
                    offline_iou=pr[f'{prefix}_iou'],candidate_coobs=online,qualified_coobs=qualified)
                if online:
                    decision_table.append(item)
                tracks[method,arm].append(item)
    segments=[]
    totals={}
    for method in METHODS:
        totals[method]={}
        for arm in ARMS:
            cases=tracks[method,arm]
            summary={}
            for kind in ('candidate_coobs','qualified_coobs'):
                good=[r for r in cases if r[kind]]
                bands=[]
                for row in good:
                    if bands and near(bands[-1][-1]['decision_sim_time_s']+bands[-1][-1]['left_hold_s'],
                                      row['decision_sim_time_s']) and bands[-1][-1]['step']+1==row['step']:
                        bands[-1].append(row)
                    else:
                        bands.append([row])
                if good:
                    ids={r['frame_uid']:r for r in good}
                    times=[r['sample_sim_time_s'] for r in ids.values()]
                    span=round(max(times)-min(times),12)
                else:
                    ids={}
                    span=None
                combined=[]
                for band in bands:
                    u={r['frame_uid']:r for r in band}
                    times=[r['sample_sim_time_s'] for r in u.values()]
                    start,end=band[0]['decision_sim_time_s'],band[-1]['decision_sim_time_s']+band[-1]['left_hold_s']
                    combined.append(dict(method=method,arm=arm,kind=kind,
                        start_step=band[0]['step'],last_boundary_step=band[-1]['step'],
                        start_sim_time_s=start,end_sim_time_s=end,duration_s=round(end-start,12),
                        unique_exposures=len(u),first_frame_id=band[0]['frame_id'],last_frame_id=band[-1]['frame_id'],
                        longest_consecutive_exposures=longest_consecutive(sorted(r['frame_id'] for r in u.values())),
                        first_last_exposure_span_s=round(max(times)-min(times),12),
                        unique_tactile_samples=len({r['tactile_id'] for r in band}),
                        contact_modes='|'.join(sorted({r['contact_mode_at_decision'] for r in band
                                                      if r['contact_mode_at_decision']}))))
                segments.extend(combined)
                summary[kind]=dict(unique_exposures=len(ids),
                    unique_contact_sampled_exposures=sum(bool(r['contact_mode_at_exposure']) for r in ids.values()),
                    exposure_uids=list(ids),first_last_exposure_span_s=span,
                    unique_tactile_samples=len({r['tactile_id'] for r in good}),
                    continuous_intervals=len(combined),
                    longest_consecutive_exposures=max((r['longest_consecutive_exposures'] for r in combined),default=0),
                    total_duration_s=round(sum(r['duration_s'] for r in combined),12),
                    longest_continuous_s=max((r['duration_s'] for r in combined),default=0.),
                    target_any_contiguous_segment=any(r['longest_consecutive_exposures']>=5 and
                        r['first_last_exposure_span_s']>=.250 for r in combined))
            totals[method][arm]=summary
    return decision_table,segments,totals



def tactile_table(paths, decisions, delivered):
    first_r0={}
    r0=rows(paths['tactile/r0_decisions.jsonl']) if 'tactile/r0_decisions.jsonl' in paths else []
    for item in r0:
        legal=item.get('legal_input') or {}
        sid=legal.get('sample_id')
        if sid and sid not in first_r0:
            state=item['r0']['methods']['R0_quality']
            first_r0[sid]=(legal,item,state)
    observed=defaultdict(list)
    for d in decisions:
        current=d['sensed_tactile']
        if current.get('sample_id'):
            observed[current['sample_id']].append((d['source_step'],current))
    by_source={x['source_step']:x for x in delivered}
    if 'tactile/abstract_samples.jsonl' in paths:
        acquired=rows(paths['tactile/abstract_samples.jsonl'])
        require(len({r['source_step'] for r in acquired})==len(acquired), 'Duplicate acquired tactile sample')
    else:
        acquired=delivered
    result=[]
    for s in acquired:
        packet=by_source.get(s['source_step'],{})
        if packet:
            require(s['source_time_s']==packet['source_time_s'] and s['left']==packet['left'] and
                    s['right']==packet['right'], 'Acquired tactile sample differed from delivery')
        id_=packet.get('sample_id')
        legal,item,state=first_r0.get(id_,({},{},{}))
        uses=observed[id_]
        label=packet.get('response_class')
        result.append(dict(sample_id=id_,source_step=s['source_step'],source_time_s=s['source_time_s'],
            delivery_step=packet.get('delivery_step'),delivery_time_s=packet.get('delivery_time_s'),
            source_ns=s.get('source_monotonic_ns'),delivery_ns=packet.get('delivery_monotonic_ns'),
            publish_ns=packet.get('publish_monotonic_ns'),receive_ns=packet.get('receive_monotonic_ns'),
            left_response=s['left'],right_response=s['right'],valid_left=s['valid_left'],valid_right=s['valid_right'],
            valid=bool(packet and label in ('valid_zero','valid_nonzero')),nonzero=label=='valid_nonzero',
            acquisition_status=s.get('attempt_status'),delivery_class=label,
            stale_at_first_consumer_reference=(not uses[0][1].get('usable') and uses[0][1].get('age_s') is not None
                                               and uses[0][1]['age_s']>.040) if uses else None,
            storage_or_use_expiry_recorded=any(s['age_s'] is not None and s['age_s']>.040 for _,s in uses),
            first_r0_decision_step=legal.get('decision_step'),first_r0_decision_time_s=legal.get('decision_time_s'),
            r0_wall_use_ns=item.get('decision_used_monotonic_ns'),r0_state=state.get('contact_state'),
            r0_valid=state.get('decision_valid')))
    require(set(by_source) <= {x['source_step'] for x in acquired},'Delivery has no acquired tactile sample')
    return result



def run(root,trial,supervision,output):
    (paths,physics,source,decisions,touch,frames,exposures,match,latency,none_exposed,miss_good)=trial_rows(root,trial,supervision)
    pairs,segments,summary=summarize_coobs(physics,decisions,touch,match)
    originals=rows(paths['decisions/stop_receipts.jsonl']) if 'decisions/stop_receipts.jsonl' in paths else []
    events={name:next((row for row in originals if row['event']==name),None) for name in
        ('unilateral_closure_paused','r0_contact_confirmed','stop_request_origin','hold_reference_written',
         'hold_feedback_confirmed','physical_stop_confirmed','contact_lost_after_latch')}
    events.update(first_solver_finger_contact=contact_event(next((r for r in physics if active_contacts(r,False)),None)),
                  first_guarded_pad_force=contact_event(next((r for r in physics if active_contacts(r)),None)),
                  first_nonzero_tactile_delivery=next((r for r in touch if r['response_class']=='valid_nonzero'),None))
    stop=read(paths['decisions/stop_summary.json']) if 'decisions/stop_summary.json' in paths else {}
    events['actual_stop_summary']=stop
    ref_dir=root.parent/'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9'
    rel='results/coobs/coobservation_summary.json'
    archive={line[66:]:line[:64] for line in (ref_dir/'SHA256SUMS').read_text().splitlines()}
    baseline=ref_dir/rel
    require(digest(baseline)==archive[rel],'Prior online M3 comparison receipt changed')
    old=read(baseline)
    previous={m:old['per_method'][m]['M3']['qualified_coobs'] for m in METHODS}
    m3_status={}
    for method in METHODS:
        seen=[r for r in exposures if r['method']==method]
        touch_rows=[r for r in seen if r['active_contact_at_exposure']]
        gate_counts={}
        for arm in ARMS:
            p=arm.lower()
            gate_counts[arm]={f'Q{i}':dict(Counter(r.get(f'{p}_q{i}_state') or 'MISSING' for r in seen)) for i in (1,2)}
        m3_status[method]=dict(m3_updates=sum(r['m3_update'] for r in seen),
            positive_added_updates=sum(bool(r['m3_update'] and r['added_px']) for r in seen),
            actual_fresh_tracker_frames=sum(r['actual_tracker_current'] for r in seen),
            updates_on_scheduled_detector_miss=sum(r['detector_missed_with_m3'] for r in seen),
            positive_updates_on_scheduled_detector_miss=miss_good.get(method,0),
            nonvalid_gate_candidate_not_available_count=none_exposed.get(method,0), quality_status_counts=gate_counts,
            contact_iou_m0=stats([r['m0_iou'] for r in touch_rows]),
            contact_iou_m3=stats([r['m3_iou'] for r in touch_rows]),
            contact_tp_m0=sum(r['m0_tp_px'] for r in touch_rows if r['m0_tp_px'] is not None),
            contact_tp_m3=sum(r['m3_tp_px'] for r in touch_rows if r['m3_tp_px'] is not None),
            contact_fp_m0=sum(r['m0_fp_px'] for r in touch_rows if r['m0_fp_px'] is not None),
            contact_fp_m3=sum(r['m3_fp_px'] for r in touch_rows if r['m3_fp_px'] is not None),
            contact_fn_m0=sum(r['m0_fn_px'] for r in touch_rows if r['m0_fn_px'] is not None),
            contact_fn_m3=sum(r['m3_fn_px'] for r in touch_rows if r['m3_fn_px'] is not None),
            contact_added_correct_px=sum(r['added_correct_px'] or 0 for r in touch_rows),
            contact_added_error_px=sum(r['added_error_px'] or 0 for r in touch_rows))
        joined=summary[method]['M3']['qualified_coobs']
        joined['previous_online_qualified_exposures']=previous[method]['unique_exposures']
        joined['previous_online_longest_continuous_s']=previous[method]['longest_continuous_s']
        joined['current_minus_previous_online_continuous_s']=round(joined['longest_continuous_s']-
            previous[method]['longest_continuous_s'],12)
        for label,subset in (('all',seen),('contact',touch_rows)):
            denom=len(subset)
            def count_true(fn):
                return sum(bool(fn(row)) for row in subset)
            m3_status[method][label+'_coverage']=dict(exposures=denom,
                missing_truth=count_true(lambda r:not r['truth_available']),
                candidate_missing_m0=count_true(lambda r:not r['m0_candidate_present']),
                candidate_missing_m3=count_true(lambda r:not r['m3_candidate_present']),
                published_usable_m3=count_true(lambda r:r['m3_available_mask_sha256']),
                actual_fresh_tracker=count_true(lambda r:r['actual_tracker_current']),
                fresh_but_recovery_skipped=count_true(lambda r:r['actual_tracker_current'] and not r['m3_update']),
                updated_but_no_added_pixels=count_true(lambda r:r['m3_update'] and not r['added_px']),
                iou_ge_05_m0=count_true(lambda r:r['m0_iou'] is not None and r['m0_iou']>=.50),
                iou_ge_05_m3=count_true(lambda r:r['m3_iou'] is not None and r['m3_iou']>=.50),
                gate_and_iou_ge_05_m3=count_true(lambda r:r['m3_available_mask_sha256'] and r['m3_iou'] is not None and r['m3_iou']>=.50),
                candidate_iou_m0=stats([r['m0_iou'] for r in subset]),candidate_iou_m3=stats([r['m3_iou'] for r in subset]),
                pixel_totals_scope='Masks with matched independent truth only; no mask or unknown truth stays missing',
                pixel_totals={arm:{k:sum(r[arm+'_'+k+'_px'] or 0 for r in subset) for k in ('tp','fp','fn')} for arm in ('m0','m3')},
                missing_mask_visible_truth_pixels={arm:sum(r['visible_truth_area_px'] or 0 for r in subset
                    if not r[arm+'_candidate_present'] and r['truth_available']) for arm in ('m0','m3')},
                fn_if_missing_mask_is_empty={arm:sum((r[arm+'_fn_px'] or 0) if r[arm+'_candidate_present']
                    else (r['visible_truth_area_px'] or 0) for r in subset if r['truth_available']) for arm in ('m0','m3')},
                added_correct_px=sum(r['added_correct_px'] or 0 for r in subset),
                added_error_px=sum(r['added_error_px'] or 0 for r in subset),
                partial_out_of_frame=count_true(lambda r:r['fov_truncated'] is True and (r['projected_area_in_image_px'] or 0)>0),
                fully_out_of_frame=count_true(lambda r:r['fov_truncated'] is True and r['projected_area_in_image_px']==0),
                known_full_projection_ratio=count_true(lambda r:r['full_projection_ratio'] is not None))
    qualified=[summary[m]['M3']['qualified_coobs'] for m in METHODS]
    total_dedup={kind:dict(unique_exposures=len({r['frame_uid'] for r in pairs if r['arm']=='M3' and r[kind]}),
                           unique_tactile_samples=len({r['tactile_id'] for r in pairs if r['arm']=='M3' and r[kind]}))
                 for kind in ('candidate_coobs','qualified_coobs')}
    status=('PASS' if any(r['target_any_contiguous_segment'] for r in qualified)
            else 'PARTIAL' if any(r['unique_exposures'] for r in qualified) else 'NO_QUALIFIED_COOBSERVATION')
    output.mkdir(exist_ok=False,parents=True)
    contact=[r for r in exposures if r['active_contact_at_exposure']]
    used={(r['frame_uid'],r['method'],r['arm'],kind) for r in pairs
          for kind in ('candidate_coobs','qualified_coobs') if r[kind]}
    for r in exposures:
        for arm in ARMS:
            for k in ('candidate_coobs','qualified_coobs'):
                r[f'{arm.lower()}_{k}']=(r['frame_uid'],r['method'],arm,k) in used
    def write_table(name,data):
        if data:
            table(output/name,data)
        else:
            (output/name).write_text('method,frame_id,evidence_status\n',encoding='utf-8')
    write_table('exposure_evaluation.csv',exposures)
    write_table('contact_exposure_evaluation.csv',contact)
    write_table('decision_coobservation.csv',pairs)
    write_table('coobservation_segments.csv',segments)
    write_table('online_latency_by_exposure.csv',latency)
    write_table('tactile_sample_evaluation.csv',tactile_table(paths,decisions,touch))
    wall={k:{name:stats([r[name] for r in latency if k=='all' or k==r['group']])
             for name in (*DURATIONS,'consumer_to_integration_ms')} for k in ('all','detector_scheduled','tracking_only')}
    frame_hz=read(root/'configs/observation_vision.json')['camera_fps']
    cap_period=1000/frame_hz
    budget={}
    for k in ('all','detector_scheduled','tracking_only'):
        v=[r['capture_to_consume_end_ms'] for r in latency
           if (k=='all' or k==r['group']) and r['capture_to_consume_end_ms'] is not None]
        budget[k]=dict(n=len(v),within_nominal_camera_period=sum(x<=cap_period for x in v),
                       above_nominal_camera_period=sum(x>cap_period for x in v))
    summary_clock=dict(status='PASS' if latency and all(r['postgate_clock_verified'] for r in latency) else 'PARTIAL',
        clock='same isolated process CLOCK_MONOTONIC; stage fields are milliseconds, simulation ages are seconds',
        exposure_count=len(latency),postgate_exposures_verified=sum(r['postgate_clock_verified'] for r in latency),
        groups=wall,simulation_locked_step_age_at_delivery_s=stats([r['age_at_delivery_sim_s'] for r in latency]),
        current_or_future_hardware_deadline_certified=False,
        evaluated_to_consumer_completion=True, declared_capture_fps=frame_hz,
        verified_actual_next_integrations=sum(r['next_integration_start_ns'] is not None for r in latency),
        completed_without_next_integration=sum(r['postgate_clock_verified'] and r['next_integration_start_ns'] is None for r in latency),
        timestamped_integrations_without_successor_trace=sum(r['next_integration_has_successor_trace'] is False for r in latency),
        nominal_sim_camera_period_ms=cap_period,wall_time_against_sim_camera_period_diagnostic=budget,
        completed_before_physics_resumed=sum(r['next_integration_start_ns'] is not None for r in latency))
    frame_uids={f['frame_uid'] for f in frames}
    result=dict(status=status, formal_exposures=len(frames),
        exposures_by_actual_phase=dict(Counter(r['phase'] for r in frames)),
        contact_sampled_exposures=len({r['frame_uid'] for r in contact}),
        legal_anchor_count=sum(r['accepted_detector_anchor'] for r in frames),
        scheduled_detector_calls=sum(r['detection_scheduled'] for r in frames),
        truth_matched_exposures=len({r['frame_uid'] for r in exposures if r['truth_available']}),
        guarded_contact_boundary_modes=dict(Counter(side(r) for r in physics if side(r))),
        tactile_delivered=len(touch),tactile_nonzero_delivered=sum(r['response_class']=='valid_nonzero' for r in touch),
        actual_decision_boundaries=len(decisions),per_method=summary,per_method_visual=m3_status,
        deduplicated_across_v1_and_v2=total_dedup,
        candidate_threshold=dict(minimum_consecutive_different_contact_exposures=5,min_exposure_span_s=.250,mask_iou=.50,
                                 visual_age_s=.200,tactile_age_s=.040),
        previous_online_comparison={'relative_parent':ref_dir.name+'/'+rel,'sha256':archive[rel],
            'formal_exposures':old['formal_exposures'],'legal_anchor_count':old['legal_anchor_count'],
            'scheduled_detector_calls':old['scheduled_detector_calls'],'per_method_visual':old['per_method_visual']},
        terminal_unindexed_detector_receipts=[r['frame_uid'] for r in rows(paths['vision/detections.jsonl'])
            if r['frame_uid'] not in frame_uids],
        detector_status_counts=dict(Counter(r.get('detection_status') for r in frames if r['detection_scheduled'])),
        legal_anchor_rate_per_scheduled=sum(r['accepted_detector_anchor'] for r in frames)/max(1,sum(r['detection_scheduled'] for r in frames)),
        detector_no_detection_rate_per_scheduled=sum(r['detection_scheduled'] and r.get('detection_status')=='no_detection' for r in frames)/max(1,sum(r['detection_scheduled'] for r in frames)),
        original_online_records_preserved=True,full_projection_unknown_frames=len({r['frame_uid'] for r in exposures
             if r['full_projection_ratio'] is None}),R3=None,
        scientific_scope='simulation-derived online-in-loop MuJoCo observation; abstract tactile; independent raster qualification',
        original_initialization_group_unchanged=False,new_independent_initializations=1,new_object_instances=0,
        inputs={'online_prediction_seal':ref(root,root/SEAL),
                'supervision':ref(root,supervision) if supervision else None},
        files={p.name:digest(p) for p in output.glob('*.csv')})
    save(output/'coobservation_summary.json',result)
    save(output/'online_latency_summary.json',summary_clock)
    save(output/'events_timeline.json',events)
    transitions=[]
    for m in METHODS:
        prev=None
        for r in [x for x in exposures if x['method']==m]:
            regime=(bool(r['m3_available_mask_sha256']),r['fov_truncated'],r['m3_q1_state'],r['m3_q2_state'])
            if prev is not None and prev!=regime:
                transitions.append(dict(method=m,frame_uid=r['frame_uid'],source_step=r['source_step'],
                    sim_time_s=r['source_time_s'],previous=prev,current=regime,
                    added_correct_px=r['added_correct_px'],added_error_px=r['added_error_px'],mask_iou=r['m3_iou']))
            prev=regime
    save(output/'recovery_and_visibility_events.json',{'regime_fields':['m3_available','fov_truncated','Q1','Q2'],
        'transitions':transitions,'exposure_is_unit':True,'unknown_projection_kept_null':True})
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path,required=True)
    p.add_argument('--seal',action='store_true')
    p.add_argument('--supervision',type=Path)
    p.add_argument('--output',type=Path)
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    trial=(root/a.trial).resolve(strict=True)
    require(root/'raw' in trial.parents,'Trial output must be in this version')
    if a.seal:
        seal_predictions(root,trial)
    else:
        gt=(root/a.supervision).resolve(strict=True) if a.supervision else None
        o=(root/(a.output or 'results/coobs')).resolve()
        require(root/'results' in o.parents,'Offline results must stay inside this SSD version')
        print(json.dumps(run(root,trial,gt,o),ensure_ascii=False,indent=2,allow_nan=False))
