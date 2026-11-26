"""Summarize sealed RUN observations and separately computed visible-mask IoU."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics

METHODS=('V1','V2')
QUALITY_STATES=('VALID','UNCERTAIN','REJECTED')
IOU_LIMIT=.50
ROUND_OFF=1e-10
MOTION_PHASE='motion'


def read_rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines()]


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024**2),b''):
            h.update(block)
    return h.hexdigest()


def require(ok, why):
    if not ok:
        raise ValueError(why)


def index(records, keys):
    indexed={tuple(row[k] for k in keys):row for row in records}
    require(len(indexed)==len(records),'DUPLICATE_OBSERVATION_KEY')
    return indexed


def score(row, name):
    val=row.get('mask_iou',{}).get(name)
    require(val is None or (type(val) in (int,float) and 0<=val<=1),'INVALID_OFFLINE_IOU')
    return val


def distribution(values):
    if not values:
        return {'n':0,'min':None,'median':None,'p95':None,'max':None}
    xs=sorted(values)
    return dict(n=len(xs),min=xs[0],median=statistics.median(xs),
                p95=xs[math.ceil(.95*len(xs))-1],max=xs[-1])


def movement(previous, current):
    if previous is None:
        return None,None
    p,q=previous['camera_pose'],current['camera_pose']
    t=math.sqrt(sum((a-b)**2 for a,b in zip(p['position_m'],q['position_m'])))
    d=math.sqrt(sum((a-b)**2 for row,col in zip(p['R_world_from_optical'],q['R_world_from_optical'])
                    for a,b in zip(row,col)))
    return t,d


def checked_truth(row, frame, base):
    if not row:
        return
    require(row['sim_time_s']==frame['source_time_s'] and row['snapshot_sha256']==frame['capture_state_sha256'],
            'SUPERVISION_FRAME_STATE_OR_CLOCK_MISMATCH')
    pointer=row['visible_mask']
    mask_path=(base/pointer['path']).resolve(strict=True)
    require(base in mask_path.parents and digest(mask_path)==pointer['sha256'],'SUPERVISION_MASK_HASH_MISMATCH')


def metrics(online, supervision, worker_path):
    worker=read(worker_path)
    run_id=worker['run_id']
    ptrs={'frames':online/'frames.jsonl','predictions':online/'detections.jsonl',
          'tracker':online/'tracking_q1.jsonl','visible_evaluation':supervision,'origin_worker':worker_path}
    run_frames=read_rows(ptrs['frames'])
    det=index(read_rows(ptrs['predictions']),('run_id','frame_id','source_step'))
    tracks=index(read_rows(ptrs['tracker']),('run_id','frame_id','source_step','method'))
    truth=index(read_rows(ptrs['visible_evaluation']),('run_id','frame_id','source_step'))
    gate_reference=worker.get('runtime_anchor_gate')
    gates={}
    if gate_reference is not None:
        gate_path=worker_path.parent/'formal_first_anchor_gate.json'
        require(digest(gate_path)==gate_reference['sha256'],'RUNTIME_ANCHOR_GATE_SHA_MISMATCH')
        gates=read(gate_path)
        require(gates['run_id']==run_id and gates['before_any_reference_or_step'] and
                gates['real_mj_step_calls']==gates['ctrl_write_calls']==0,'RUNTIME_ANCHOR_GATE_MISMATCH')
        ptrs['anchor_gate']=gate_path
    gate_anchor=(worker.get('fresh_runtime_anchor') or {}).get('frame_uid')
    first_correct=None
    found_gate=None
    gate_frame_id=None
    previous=None
    previous_good={name:None for name in METHODS}
    scopes={name:{'status':Counter(),'q1_decision':Counter(),'q1_confusion':Counter(),
                  'q1_reasons':Counter(),'tracking_reasons':Counter(),'iou':[],'span_s':0.,'moving_span_s':0.,
                  'moving_updates':[],'operational_moving_updates':[]}
            for name in METHODS}
    anchor_rows=[]
    prior_mask_sha={}
    supervised_raster_mismatches=[]
    output=[]
    latency={key:[] for key in ('scheduled_yolo','unscheduled_yolo')}
    incomplete=0
    for i,frame in enumerate(run_frames):
        key=(run_id,i,frame['source_step'])
        require(frame['frame_id']==i and frame['run_id']==run_id and frame['sequence_phase']=='RUN'
                and frame['formal_run_exposure'] and frame['frame_uid']==f'{run_id}:RUN:{i}',
                'NONFORMAL_OR_INCONSISTENT_FRAME')
        d=det[key]
        require(d['frame_uid']==frame['frame_uid'] and d['status']==frame['detection_status']
                and d['scheduled']==frame['detection_scheduled'],'DETECTOR_FRAME_MISMATCH')
        if not frame['consumer_completed']:
            incomplete+=1
            require(i==len(run_frames)-1,'INCOMPLETE_FRAME_IS_NOT_TERMINAL')
            continue
        supervision_row=truth.get(key,{})
        checked_truth(supervision_row,frame,supervision.parent.parent.resolve())
        require(supervision_row,'COMPLETED_FRAME_WITHOUT_OFFLINE_SUPERVISION_ROW')
        raster_matches=(supervision_row['rgb_matches_online'] and supervision_row['depth_matches_online'] and
                        supervision_row['appearance_config_sha256']==frame['appearance']['config_sha256'])
        if not raster_matches:
            supervised_raster_mismatches.append(i)
        completed_ns=frame['processing_completed_ns']
        boundary=(run_frames[i+1]['source_time_s'] if i+1<len(run_frames) else worker['terminal_simulation_time_s'])
        span=boundary-frame['source_time_s']
        require(span>=0,'NON_MONOTONE_EXPOSURE_BOUNDARY')
        stamps=[frame[k] for k in ('capture_started_ns','published_ns','received_ns','used_ns','processing_completed_ns')]
        require(stamps==sorted(stamps) and frame['delivery_step']>=frame['source_step'] and
                (previous is None or previous['processing_completed_ns']<frame['received_ns']),'DELIVERY_NOT_CAUSAL')
        direction='scheduled_yolo' if frame['detection_scheduled'] else 'unscheduled_yolo'
        latency[direction].append(dict(sample_to_publish_ms=(stamps[1]-stamps[0])/1e6,
            sample_to_receive_ms=(stamps[2]-stamps[0])/1e6,sample_to_consumer_start_ms=(stamps[3]-stamps[0])/1e6,
            sample_to_consumer_finish_ms=(stamps[4]-stamps[0])/1e6,
            lockstep_wait_ms=frame['camera_step_wait_wall_ns']/1e6,
            simulation_age_at_use_s=frame['observation_age_at_use_sim_s']))
        translation,rotation=movement(previous,frame)
        moved=(frame['phase']==MOTION_PHASE and translation is not None and
               (translation>ROUND_OFF or rotation>ROUND_OFF))
        sy=score(supervision_row,'YOLO') if raster_matches else None
        if frame['accepted_detector_anchor']:
            require(d['mask'] and d['status']=='qualified_anchor','ACCEPTED_ANCHOR_WITHOUT_FROZEN_MASK')
            verified=sy>=IOU_LIMIT if sy is not None else None
            anchor_rows.append(dict(frame_uid=frame['frame_uid'],frame_id=i,source_step=frame['source_step'],
                                    sim_time_s=frame['source_time_s'],iou=sy,matched_carton=verified))
            if frame['frame_uid']==gate_anchor:
                found_gate=anchor_rows[-1]
                gate_frame_id=i
            if first_correct is None and verified is True:
                first_correct=i
        for method,scope in scopes.items():
            tr=tracks[(*key,method)]
            require(tr['frame_uid']==frame['frame_uid'] and tr['processing_completed_ns']==completed_ns,
                    'TRACK_AND_Q1_FRAME_MISMATCH')
            state=tr['visual_quality_status']
            gate=tr['q1_state']
            require(gate in QUALITY_STATES,'UNKNOWN_Q1_STATE')
            scope['status'][state]+=1
            scope['q1_decision'][gate]+=1
            scope['q1_reasons'][tr['q1_reason']]+=1
            reason=tr['visual_reject_reason']
            if reason:
                scope['tracking_reasons'][str(reason)]+=1
            if tr['last_detector_anchor_frame'] is None and not tr['detector_valid']:
                scope['status']['uninitialized']=scope['status']['uninitialized']+1
            value=score(supervision_row,method) if raster_matches else None
            state_span=scope.setdefault('q1_state_span_s',Counter())
            state_span[gate]+=span
            mask_sha=(tr['mask'] or {}).get('sha256')
            new_mask_raster=mask_sha is not None and mask_sha!=prior_mask_sha.get(method)
            prior_mask_sha[method]=mask_sha
            band=None if value is None else 'good' if value>=IOU_LIMIT else 'bad'
            if band:
                scope['iou'].append(value)
                scope['q1_confusion'][f'{gate}_{band}']+=1
            else:
                scope['q1_confusion']['no_evaluable_mask']+=1
            after_correct=first_correct is not None and i>first_correct
            is_update=(state=='tracker_update' and tr['tracker_valid'] and tr['visual_valid'] and tr['is_new_observation'])
            if is_update:
                scope['status']['tracker_updates_with_yolo_dispatch' if frame['detection_scheduled'] else
                                'tracker_updates_without_yolo_dispatch']+=1
                scope['status']['tracker_updates_with_iou_pass' if band=='good' else
                                'tracker_updates_below_iou_threshold' if band=='bad' else
                                'tracker_updates_without_evaluable_iou']+=1
            moving_update=bool(moved and is_update and new_mask_raster and after_correct)
            moving_after_gate=bool(moved and is_update and new_mask_raster and gate_frame_id is not None and i>gate_frame_id)
            if moving_after_gate:
                scope['operational_moving_updates'].append(i)
            if is_update and after_correct:
                scope['status']['valid_update_after_verified_anchor']+=1
                if not frame['detection_scheduled']:
                    scope['status']['valid_update_without_yolo_after_verified_anchor']+=1
            if moving_update:
                scope['moving_updates'].append(i)
                if band=='good':
                    scope['status']['moving_valid_update_with_iou_pass']+=1
            if is_update and after_correct:
                prev_good=previous_good[method]
                if prev_good is not None:
                    duration=frame['source_time_s']-prev_good[0]
                    scope['span_s']+=duration
                    if moving_update and prev_good[1]:
                        scope['moving_span_s']+=duration
                previous_good[method]=(frame['source_time_s'],moving_update)
            else:
                previous_good[method]=None
            output.append(dict(run_id=run_id,frame_uid=frame['frame_uid'],frame_id=i,source_step=frame['source_step'],
                source_time_s=frame['source_time_s'],phase=frame['phase'],method=method,detection_scheduled=frame['detection_scheduled'],
                detector_accepted=frame['accepted_detector_anchor'],detector_iou=sy,tracker_status=state,
                tracker_update=is_update,new_tracker_mask_raster=new_mask_raster,supervisor_raster_matches=raster_matches,
                tracker_iou=value,q1_state=gate,q1_reason=tr['q1_reason'],q1_state_span_s=span,
                camera_translation_from_previous_m=translation,camera_rotation_matrix_delta_frobenius=rotation,
                moving_update_after_verified_anchor=moving_update,moving_update_after_runtime_gate_anchor=moving_after_gate,
                supervised_state_sha256=frame['capture_state_sha256'],
                raw_rgb_sha256=frame['rgb_sha256']))
        previous=frame
    require(len(run_frames)==len(det) and len(run_frames)-incomplete==worker['complete_visual_capture_calls'],
            'FORMAL_FRAME_COUNTS_DISAGREE')
    require(gate_anchor is None or (found_gate is not None and gate_frame_id==0 and gates['status']=='PASS'),
            'GATE_ANCHOR_NOT_FROM_FIRST_SEALED_RUN_FRAME')
    require(worker['real_mj_step_calls']==0 or gate_frame_id==0,'PHYSICAL_RUN_WITHOUT_FORMAL_FIRST_ANCHOR')
    for scope in scopes.values():
        c=scope['q1_confusion']
        good,bad=(sum(c[f'{g}_{kind}'] for g in QUALITY_STATES) for kind in ('good','bad'))
        scope['q1_good_denominator']=good
        scope['q1_bad_denominator']=bad
        scope['q1_false_accept_rate']=c['VALID_bad']/bad if bad else None
        scope['q1_reject_good_rate']=c['REJECTED_good']/good if good else None
        scope['q1_withhold_good_rate']=(c['REJECTED_good']+c['UNCERTAIN_good'])/good if good else None
        durations=scope.get('q1_state_span_s',{})
        covered=sum(durations.values())
        scope['q1_by_time_coverage']=dict(time_basis='left-held RUN evidence between sealed exposure boundaries through terminal simulation time',
            assessed_duration_s=covered,valid_duration_s=durations.get('VALID',0.),
            valid_fraction=durations.get('VALID',0.)/covered if covered else None)
        scope['iou']=distribution(scope['iou'])
    totals={k:{field:distribution([item[field] for item in values])
               for field in ('sample_to_publish_ms','sample_to_receive_ms','sample_to_consumer_start_ms',
                             'sample_to_consumer_finish_ms','lockstep_wait_ms','simulation_age_at_use_s')}
            for k,values in latency.items()}
    summary=dict(status='DEVELOPMENT_ARCHIVE_SCORED',run_id=run_id,source_group_id=worker['source_group_id'],
        simulation_derived=True,independent_rejection_validation=False,scope='separate offline visible-mask annotations',
        iou_threshold=IOU_LIMIT,camera_motion_rule=f'{MOTION_PHASE}; actual consecutive transform changes above numerical tolerance',
        motion_numeric_tolerance=ROUND_OFF,online_formal_frames=len(run_frames),completed_formal_frames=len(run_frames)-incomplete,
        terminal_incomplete_formal_frames=incomplete,scheduled_yolo=sum(f['detection_scheduled'] for f in run_frames),
        actual_yolo_calls=sum(f['inference_started_ns'] is not None for f in run_frames),
        supervised_frame_count=len(truth),supervised_raster_mismatches=supervised_raster_mismatches,
        anchors=anchor_rows,correct_anchor_count=sum(r['matched_carton'] is True for r in anchor_rows),
        runtime_anchor_gate_status=gates.get('status'),runtime_anchor_gate_frame=found_gate,
        tracker_and_quality=scopes,latency_by_detector_scheduling=totals,
        source_sha256={name:digest(p) for name,p in ptrs.items()},new_integrations=0)
    return summary,output


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--online',type=Path,required=True)
    parser.add_argument('--supervision-index',type=Path,required=True)
    parser.add_argument('--worker-result',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    opts=parser.parse_args()
    summary,tracked=metrics(opts.online.resolve(),opts.supervision_index.resolve(),opts.worker_result.resolve())
    opts.output.mkdir(exist_ok=True)
    with (opts.output/'appearance_tracking_metrics.json').open('x',encoding='utf-8') as stream:
        json.dump(summary,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')
    if tracked:
        with (opts.output/'appearance_tracking_per_exposure.csv').open('x',encoding='utf-8',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(tracked[0]))
            writer.writeheader()
            writer.writerows(tracked)
    print(json.dumps(summary,ensure_ascii=False,allow_nan=False))


if __name__=='__main__':
    main()
