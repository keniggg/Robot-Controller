"""Read-only runtime and exact-input archive verification after the prediction seal."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np


METHODS=('V1','V2')
TIMING=('capture_start_ns','capture_end_ns','detector_start_ns','detector_end_ns','tracker_start_ns',
        'tracker_end_ns','M3_start_ns','M3_end_ns','Q1_start_ns','Q1_end_ns','Q2_start_ns','Q2_end_ns',
        'publish_ns','receive_ns','consume_ns','consume_end_ns')
CONTACT='SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508'
REGION='SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561'


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as file:
        for block in iter(lambda:file.read(1048576),b''):
            digest.update(block)
    return digest.hexdigest()


def json_object(path):
    return json.loads(path.read_bytes())


def json_rows(path):
    with path.open(encoding='utf-8') as f:
        return [json.loads(line) for line in f]


def by(rows,keys):
    out={}
    for row in rows:
        key=tuple(row[k] for k in keys)
        need(key not in out,'Duplicate immutable identity '+str(key))
        out[key]=row
    return out


def reference(archive, relative, digest):
    path=(archive/relative).resolve(strict=True)
    need(archive in path.parents and path.is_file() and sha(path)==digest,'File or hash mismatch: '+str(relative))
    return path


def index(archive):
    return {ln[66:]:ln[:64] for ln in (archive/'SHA256SUMS').read_text(encoding='utf-8').splitlines()}


def mask(vision,asset,shape):
    if asset is None:
        return np.zeros(shape,dtype=bool)
    arr=np.load(reference(vision,asset['path'],asset['sha256']),allow_pickle=False)
    need(arr.shape==shape and arr.dtype==np.bool_ and int(arr.sum())==asset['area_px'],'Candidate asset invalid')
    return arr


def event_timings(frame,d):
    key=frame['frame_uid']
    vals=[frame[k] for k in TIMING if frame[k] is not None]
    need(vals==sorted(vals) and all(type(x) is int for x in vals),'Timestamp order or domain '+key)
    need(frame['clock_domain']==d['clock_domain'] and d['run_id']==frame['run_id']
         and d['consumer']=='ContactRuntime.accept_m3_result','Result receiver identity '+key)
    for k in TIMING[-4:]+('source_step','delivery_step','source_time_s','delivery_time_s'):
        need(frame[k]==d[k],f'Result receipt {k} mismatch '+key)
    need(frame['source_step']<=frame['delivery_step'] and frame['source_time_s']<=frame['delivery_time_s'],
         'Noncausal simulation boundary '+key)
    need((frame['detector_start_ns'] is not None and frame['detector_end_ns'] is not None)==frame['detection_scheduled'],
         'Detector stage membership '+key)


def spatial(vision,frame,record,proof,detected,is_receipted):
    key=frame['frame_uid']+'/'+record['method']
    ref=record['m3_support']
    calibration=frame['camera_intrinsics']
    shape=(calibration['height'],calibration['width'])
    need(calibration['depth_unit']=='m'
         and calibration['pixel_convention']=='integer coordinates at pixel centers, x right and y down',
         'Actual camera convention '+key)
    for asset in (record['base_mask'],record['m3_mask'],ref):
        if asset is not None:
            is_receipted(vision/asset['path'])
    with np.load(reference(vision,ref['path'],ref['sha256']),allow_pickle=False) as z:
        regions={k:z[k] for k in ('appearance','geometry','joint','unknown','search')}
    need(all(v.shape==shape and v.dtype==np.bool_ for v in regions.values()), 'Layer type/shape '+key)
    need({k:int(v.sum()) for k,v in regions.items()}==ref['support_px'],'Layer counts '+key)
    original=mask(vision,record['base_mask'],shape)
    candidate=mask(vision,record['m3_mask'],shape)
    need(record['m3_mask']==record['mask'] and record['m0_shadow']['mask']==record['base_mask'],
         'Candidate paths and M0 shadow '+key)
    appearance,geometry,joint,unknown,search=(regions[k] for k in ('appearance','geometry','joint','unknown','search'))
    need(np.array_equal(joint,appearance&geometry) and np.array_equal(candidate,original|joint)
         and np.array_equal(unknown,search&~joint) and not np.any(search&original)
         and not np.any((appearance|geometry)&~search),'M3 Boolean algebra '+key)
    need(int(joint.sum())==record['m3_added_pixels'],'Added pixel count '+key)
    if detected['accepted_detector_anchor']:
        need(detected['mask'] is not None and record['base_mask']['sha256']==detected['mask']['sha256']
             ==record['m3_mask']['sha256'] and not search.any() and not record['m3_update'],
              'Non-identical anchor passthrough '+key)
    elif record['m3_update']:
        need(record['tracker_valid'] and record['visual_valid'] and record['is_new_observation']
             and record['evidence_kind']=='tracker' and record['evidence_frame_id']==frame['frame_id']
             and record['evidence_source_step']==frame['source_step']
             and record['evidence_delivery_step']==frame['delivery_step'],'Recovery on non-current logical evidence '+key)
    else:
        need(not search.any(),'Unexpected recovery without current observation '+key)
    availability=bool(record['q1_state']=='VALID' and record['q2_state']=='VALID' and record['visual_valid']
                      and record['is_new_observation'] and record['evidence_frame_id']==frame['frame_id']
                      and record['evidence_source_step']==frame['source_step']
                      and record['evidence_delivery_step']==frame['delivery_step'] and record['m3_mask'])
    need(record['available_for_use']==proof['available']==availability,'Gate-controlled availability '+key)
    need(record['available_mask']==(record['m3_mask'] if availability else None),
         'Audit mask escaped as a current result '+key)
    identity={k:record['available_mask'][k] for k in ('sha256','area_px')} if availability else None
    need(proof['consumed_mask']==identity,'Actual receiver byte-hash mismatch '+key)
    for k in ('q1_state','q2_state','m3_update','evidence_kind'):
        need(record[k]==proof[k],'Result row and consume acknowledgement mismatch '+key)


def detector_key(det):
    accepted=det['accepted_detector_anchor']
    return (det['scheduled'],det['status'],accepted,det['mask']['sha256'] if det['mask'] else None,
            det['detector'],det['prediction_depth'])


def compare_context(new,old,detected,old_detection):
    if old is None:
        return ['SOURCE_STEP_NOT_IN_REFERENCE']
    factors=[]
    for f in ('rgb_sha256','depth_sha256','support_sha256','camera_intrinsics','camera_pose',
              'source_time_s','delivery_time_s','delivery_step','detection_scheduled'):
        if new[f]!=old[f]:
            factors.append(f)
    if detector_key(detected)!=detector_key(old_detection):
        factors.append('frozen_detector_output_evidence')
    return factors


def compare_decisions(frames,rows,deliveries,decisions):
    evidence={d['frame_uid']:d for d in deliveries}
    cursor=-1
    counts=Counter()
    candidates={m:set() for m in METHODS}
    for i,row in enumerate(decisions):
        need(row['decision_index']==i,'Missing causal decision boundary')
        step,now,clock=row['source_step'],row['simulation_time_s'],row['monotonic_ns']
        while cursor+1<len(frames) and frames[cursor+1]['delivery_step']<=step:
            cursor+=1
        current=frames[cursor] if cursor>=0 else None
        for method in METHODS:
            item=row['visual'][method]
            if current is None:
                need(item is None,'Decision used future result')
                continue
            uid=current['frame_uid']
            rec=evidence[uid]
            audit=rows[uid,method]
            need(item is not None and item['frame_uid']==uid and rec['consume_end_ns']<=clock
                 and item['consume_ns']==rec['consume_ns'],'Decision chose older/future/unconsumed result')
            age=now-current['source_time_s']
            able=bool(audit['available_for_use'] and 0<=age<=.200+1e-12
                      and current['source_time_s']<=current['delivery_time_s']<=now
                      and current['delivery_step']<=step)
            need(item['causally_available']==able and abs(age-item['age_s'])<=1e-12,
                 'Decision availability inconsistent with original visual-validity window')
            need(item['consumed_mask']==rec['methods'][method]['consumed_mask'],
                 'Decision raster hash no longer denotes consumed mask')
            tactile=row['sensed_tactile']
            joined=bool(able and tactile and tactile['usable'] and tactile['valid_nonzero'])
            need((method in row['online_candidate_methods'])==joined,'Online candidate roster disagrees with causal join')
            if joined:
                candidates[method].add(uid)
            counts['visual_references']+=1
            counts['eligible_visual_references']+=able
    return dict(decisions=len(decisions),checks=dict(counts),
                online_candidate_exposures={k:len(v) for k,v in candidates.items()})


def evaluate(root, confirm_seal):
    versions=root.parent
    contact,region=versions/CONTACT,versions/REGION
    contact_index,region_index=index(contact),index(region)
    cv='raw/contact_attempt_001/vision'
    ref_frames=by(json_rows(reference(contact,cv+'/frames.jsonl',contact_index[cv+'/frames.jsonl'])),('source_step',))
    ref_detect=by(json_rows(reference(contact,cv+'/detections.jsonl',contact_index[cv+'/detections.jsonl'])),('source_step',))
    region_rows='predictions/recovery/CONTACT__nominal/rows.jsonl'
    archive=by(json_rows(reference(region,region_rows,region_index[region_rows])),('source_step','method'))
    p=root/'raw/contact_attempt_001/vision'
    frames,tracks,deliveries,detector=[json_rows(confirm_seal(p/filename)) for filename in
             ('frames.jsonl','tracking_q1.jsonl','result_delivery.jsonl','detections.jsonl')]
    tracks=by(tracks,('frame_uid','method'))
    detector=by(detector,('frame_uid',))
    touch=root/'raw/contact_attempt_001/decisions/coobservation_candidate.jsonl'
    decision_rows=json_rows(confirm_seal(touch))
    complete=[f for f in frames if f.get('m3_result_consumer_completed')]
    need(len(deliveries)==len(complete) and len(tracks)==2*len(complete),'Sealed completed output roster differs')
    result={'total_frames':len(frames),'complete_frames':len(complete),'incomplete_frames':len(frames)-len(complete),
            'matching_current_sensor_and_detector':0,'matching_complete_prefix':0,'mismatch_causes':Counter(),
            'methods':{m:Counter() for m in METHODS},'examples':[]}
    times={group:{k:[] for k in ('capture_to_publish','capture_to_receive','capture_to_consume',
              'publish_to_receive','receive_to_consume','consume_compute','capture_to_consume_complete',
              'M3_compute','Q1_compute','Q2_compute')} for group in ('scheduled_detector','tracker_only')}
    pairs={'capture_to_publish':('capture_start_ns','publish_ns'),
           'capture_to_receive':('capture_start_ns','receive_ns'),
           'capture_to_consume':('capture_start_ns','consume_ns'),
           'publish_to_receive':('publish_ns','receive_ns'),
           'receive_to_consume':('receive_ns','consume_ns'),
           'consume_compute':('consume_ns','consume_end_ns'),
           'capture_to_consume_complete':('capture_start_ns','consume_end_ns'),
           'M3_compute':('M3_start_ns','M3_end_ns'),
           'Q1_compute':('Q1_start_ns','Q1_end_ns'),
           'Q2_compute':('Q2_start_ns','Q2_end_ns')}
    checked_reference_assets=set()

    def verify_archived_sensor_asset(relative, digest):
        bound=f'{cv}/{relative}'
        need(contact_index[bound]==digest,'Original capture manifest differs from its archive row')
        if bound not in checked_reference_assets:
            reference(contact,bound,digest)
            checked_reference_assets.add(bound)

    prefix=True
    for f,d in zip(complete,deliveries):
        uid=f['frame_uid']
        need(uid==d['frame_uid'],'Result FIFO lost source order')
        event_timings(f,d)
        timing=times['scheduled_detector' if f['detection_scheduled'] else 'tracker_only']
        for name,(begin,end) in pairs.items():
            timing[name].append(f[end]-f[begin])
        for field in ('rgb','depth','support'):
            confirm_seal(reference(p,f[field+'_path'],f[field+'_sha256']))
        detect=detector[uid,]
        if detect['mask']:
            confirm_seal(reference(p,detect['mask']['path'],detect['mask']['sha256']))
        step=f['source_step']
        old=ref_frames.get((step,))
        reasons=compare_context(f,old,detect,ref_detect.get((step,)))
        match=not reasons
        prefix &= match
        if match:
            for field in ('rgb','depth','support'):
                verify_archived_sensor_asset(old[field+'_path'],old[field+'_sha256'])
            old_detection=ref_detect[step,]
            if old_detection['mask'] is not None:
                verify_archived_sensor_asset(old_detection['mask']['path'],old_detection['mask']['sha256'])
        result['matching_current_sensor_and_detector']+=match
        result['matching_complete_prefix']+=prefix
        result['mismatch_causes'].update(reasons)
        if reasons and len(result['examples'])<15:
            result['examples'].append({'frame_id':f['frame_id'],'source_step':step,'input_difference':reasons})
        for method in METHODS:
            r=tracks[uid,method]
            spatial(p,f,r,d['methods'][method],detect,confirm_seal)
            count=result['methods'][method]
            count['spatial_and_fifo_checks']+=1
            count['true_non_anchor_updates']+=bool(r['m3_update'])
            count['Q1_status_'+r['q1_state']]+=1
            count['Q2_status_'+r['q2_state']]+=1
            count['current_updates_with_joint_addition']+=bool(r['m3_update'] and r['m3_added_pixels']>0)
            count['scheduled_current_detector_misses_with_update']+=bool(r['m3_update'] and
                                            detect['scheduled'] and detect['status']=='no_detection')
            if not match:
                continue
            a=archive[step,method]
            need(a['rgb']['sha256']==f['rgb_sha256'] and a['depth']['sha256']==f['depth_sha256'] and
                 a['support']['sha256']==f['support_sha256'] and bool(a['accepted_anchor'])==detect['accepted_detector_anchor'],
                 'Archived visual identity did not match sealed CONTACT sources')
            if detect['accepted_detector_anchor']:
                need(a['accepted_anchor']['sha256']==detect['mask']['sha256'],'Archived detector anchor SHA differs')
            for name,item,arm in (('M0',r['m0_shadow'],a['arms']['M0']),('M3',r,a['arms']['M3'])):
                same=(item['mask'] or {}).get('sha256')==arm['candidate_mask_sha256']
                q=all(item[key]==arm[key] for key in ('q1_state','q1_reason','q2_state','q2_reason'))
                count[name+'_matching_input_mask_exact']+=same
                count[name+'_matching_input_gate_exact']+=q
                count[name+'_matching_prefix_mask_exact']+=prefix and same
                count[name+'_matching_prefix_gate_exact']+=prefix and q
                if (not same or not q) and len(result['examples'])<15:
                    result['examples'].append({'frame_id':f['frame_id'],'source_step':step,'method':method,
                       'arm':name,'mask_sha_equal':same,'quality_equal':q,'complete_input_prefix_equal':prefix})
    result['distinct_reference_assets_verified_from_disk']=len(checked_reference_assets)
    result['causal_decisions']=compare_decisions(complete,tracks,deliveries,decision_rows)
    result['measured_wall_latency_ms']={
        group:{k:dict(n=len(x),min=min(x)/1e6,p50=float(np.median(x))/1e6,
                      p95=float(np.percentile(x,95))/1e6,max=max(x)/1e6) if x else dict(n=0)
               for k,x in t.items()} for group,t in times.items()}
    result['latency_scope']='CLOCK_MONOTONIC in a synchronous isolated worker with same-process result FIFO'
    # Whole simulation or identical masked observations are described as a paired replay.
    original_start='raw/contact_attempt_001/start_snapshot.json'
    current_start=json_object(confirm_seal(root/original_start))
    frozen=json_object(reference(contact,original_start,contact_index[original_start]))
    first_archived=next(iter(archive.values()))
    current_rollout=json_object(confirm_seal(root/'raw/contact_attempt_001/observation_result.json'))
    result['qualification']=dict(current_run_id=complete[0]['run_id'] if complete else None,
        reference_run_id=first_archived['rollout_id'],first_source_step=complete[0]['source_step'] if complete else None,
        parent_snapshot_state_exact=current_start['state']==frozen['state'],
        same_initial_simulation_clock=current_start['simulation_time_s']==frozen['simulation_time_s'],
        same_physical_model=current_start['model_sha256']==frozen['model_sha256'],
        current_parent_snapshot_id=current_rollout['parent_snapshot_id'],
        archived_parent_snapshot_id=first_archived['parent_snapshot_id'],
        same_parent_snapshot=current_rollout['parent_snapshot_id']==first_archived['parent_snapshot_id'],
        current_source_group_id=current_rollout['physical_source_group_id'],
        reference_source_group_id=first_archived['physical_source_group_id'],
        single_existing_physical_source_group=current_rollout['physical_source_group_id']==first_archived['physical_source_group_id'],
        new_independent_initializations=0,
        result_scope='identical-source same-input comparison conditional on inherited simulation and camera environment',
        hardware_involved=False,independent_visual_ground_truth_read=False)
    result['parent_binding']=dict(contact_version=CONTACT,region_version=REGION,
       contact_frames_sha256=contact_index[cv+'/frames.jsonl'],contact_detections_sha256=contact_index[cv+'/detections.jsonl'],
       region_predictions_sha256=region_index[region_rows])
    return result


def verifier(root,seal):
    doc=json_object(seal)
    need(doc['status']=='ONLINE_ARTIFACTS_SEALED_BEFORE_SUPERVISION'
         and doc['run_directory']=='raw/contact_attempt_001'
         and doc['supervision_in_online_prediction_file_set'] is False,'Invalid prediction seal')
    verified={}
    def lookup(path):
        actual=path.resolve(strict=True)
        need(root in actual.parents,'Source outside sealed research version')
        if actual not in verified:
            rec=doc['identity'][actual.relative_to(root).as_posix()]
            need(actual.stat().st_size==rec['bytes'] and sha(actual)==rec['sha256'],
                 'Sealed online raw file differs: '+str(actual))
            verified[actual]=rec
        return actual
    return lookup


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,required=True)
    a=cli.parse_args()
    root=a.root.resolve(strict=True)
    seal=root/'audit/online_trial_prediction_seal.json'
    need(seal.is_file(),'Cannot compare an open physical run')
    content=evaluate(root,verifier(root,seal))
    content.update(status='PASS',online_trial_prediction_seal_sha256=sha(seal))
    path=root/'results/online_vs_archived_m3_readback.json'
    with path.open('x',encoding='utf-8') as f:
        json.dump(content,f,ensure_ascii=False,indent=2)
        f.write('\n')
    print(json.dumps(content,ensure_ascii=False))


if __name__=='__main__':
    main()
