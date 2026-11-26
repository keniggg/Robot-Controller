"""Score sealed mask propagation replays in a separate, supervision-enabled process."""
import argparse
from ast import literal_eval
from bisect import bisect_right
from collections import Counter, defaultdict
import csv
import io
import json
from pathlib import Path

import numpy as np

from evaluate_known_regressions import table, truth_metadata
from regression_inputs import (
    CONTACT, SEQUENCES, SealedParents, csv_rows, digest, json_obj, jsonl, keyed, require,
)

TRACK_KEYS = ('sequence','branch','method','frame_id')
STATUS = ('GOOD','BAD','NO_CANDIDATE','UNSCORED')
POLICIES = {
    'original_Q1': ('old','old_q1_state'),
    'original_Q2': ('old','old_q2_state'),
    'causal_Q1': ('new','new_q1_state'),
    'causal_Q2': ('new','new_q2_state'),
}
MIN_IOU = 0.50


def write_json(path,value):
    with path.open('x',encoding='utf-8') as f:
        json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def number(value):
    return float(value) if value not in (None,'') else None


def ratio(num,den):
    return num/den if den else None


def canonical_file(root, ref):
    path=(root/ref['path']).resolve(strict=True)
    require(root in path.parents and digest(path)==ref['sha256'], 'Invalid source bytes: '+str(path))
    return path


def label(iou, has_prediction):
    if not has_prediction:
        return 'NO_CANDIDATE'
    if iou is None:
        return 'UNSCORED'
    return 'GOOD' if iou >= MIN_IOU else 'BAD'


def raster_centroid(mask):
    if mask is None or not mask.any():
        return (None,None)
    y,x = np.nonzero(mask)
    return float(x.mean()),float(y.mean())


def scores(mask, truth):
    base = {k:None for k in ('iou','fp_px','fn_px','tp_px','precision','recall')}
    base['area_px'] = int(mask.sum()) if mask is not None else None
    base['centroid_u'],base['centroid_v'] = raster_centroid(mask)
    if mask is None or truth is None:
        return base
    require(mask.ndim==2 and mask.shape==truth.shape and mask.dtype==np.bool_, 'Invalid raster geometry')
    tp = int(np.count_nonzero(mask & truth))
    fp,fn = base['area_px']-tp,int(truth.sum())-tp
    return {**base,'iou':ratio(tp,tp+fp+fn),'fp_px':fp,'fn_px':fn,'tp_px':tp,
            'precision':ratio(tp,tp+fp),'recall':ratio(tp,tp+fn)}


def unpack(root,ref):
    if not ref:
        return None
    path=canonical_file(root,ref)
    if path.suffix=='.npy':
        mask=np.load(path,allow_pickle=False)
    elif path.suffix=='.npz':
        with np.load(path,allow_pickle=False) as z:
            if 'mask' in z:
                mask=z['mask']
            else:
                shape=tuple(ref['shape'])
                mask=np.unpackbits(z['packed'],count=int(np.prod(shape))).reshape(shape).astype(bool)
    elif path.suffix=='.png':
        import cv2
        raw=cv2.imdecode(np.frombuffer(path.read_bytes(),dtype=np.uint8),cv2.IMREAD_GRAYSCALE)
        require(raw is not None and np.isin(raw,(0,255)).all(), 'Nonbinary PNG mask')
        mask=raw.astype(bool)
    else:
        raise ValueError('Unknown mask serialization '+str(path))
    require(mask.ndim==2 and mask.dtype==np.bool_ and mask.any(),'Candidate raster is empty or untyped')
    return mask


def load_sealed_runs(root):
    replay=root/'predictions/causal'
    rosters=root/'configs/regression_observations'
    pinned=json_obj(rosters/'observation_input_seal.json')['files']
    output={}
    refs={}
    for seq,branch in SEQUENCES:
        key=f'{seq}__{branch}'
        here=replay/key
        log=here/'causal_rows.jsonl'
        receipt=here/'causal_replay_receipt.json'
        require(receipt.is_file(), 'Missing sealed causal receipt: '+key)
        proof=json_obj(receipt)
        require(proof['status']=='PASS' and proof['supervision_loaded'] is False and
                digest(log)==proof['rows_sha256'],'Causal predictions unsealed: '+key)
        group=list(jsonl(log))
        rosterpath=rosters/(key+'.json')
        require(digest(rosterpath)==pinned[rosterpath.name],'Archive roster mismatch: '+key)
        roster=json_obj(rosterpath)
        frames=roster['frames']
        require(len(group)==proof['method_rows']==2*len(frames)==2*proof['exposures'],'Replay coverage '+key)
        for frame,pair in zip(frames,zip(group[::2],group[1::2])):
            for method,row in zip(('V1','V2'),pair):
                require((row['sequence'],row['observation_branch'],row['method'])==(seq,branch,method),'Replay source mixup')
                for k in ('frame_id','frame_uid','source_step','source_time_s','delivery_step','delivery_time_s','rgb','depth','accepted_anchor'):
                    require(row[k]==frame[k],f'{key}: bad {k}')
                require(row['source_step']<=row['delivery_step'] and row['source_time_s']<=row['delivery_time_s'],'Future input')
                require(row['q1_state']=='VALID' or not row['q1_visual'],'Invalid Q1 outbound evidence')
                require(row['q2_state']=='VALID' or not row['q2_visual'],'Invalid Q2 outbound evidence')
        output[seq,branch]=(roster['metadata'],group)
        refs[key]=dict(receipt_sha256=digest(receipt),rows_sha256=proof['rows_sha256'])
    return output,refs


def collect_scored(root, sealed, archive, origin, fixed):
    baseline=root/'results/baseline_reproduction.json'
    require(json_obj(baseline)['status']=='PASS','Unverified original replay')
    inputs=json_obj(root/'audit/immutable_inputs.json')
    old=archive.path(origin,'results/regression_metrics/regression_exposure_results.csv',
                      inputs['archived_score_inputs']['results/regression_metrics/regression_exposure_results.csv'])
    older=keyed(list(csv_rows(old)),('sequence','observation_branch','method','frame_id'))
    px=keyed(list(csv_rows(archive.path(origin,'results/diagnosis/pixel_quality_full.csv'))),('method','frame_id'))
    labels=truth_metadata(archive)
    groups=defaultdict(list)
    for (sequence,branch),(meta,records) in sealed.items():
        tail=meta['terminal_time_s']
        for i in range(0,len(records),2):
            rr=records[i]
            frame_id=rr['frame_id']
            gt=labels[sequence,branch,'V1',frame_id]
            gtref=gt['truth']
            truth=np.load(canonical_file(archive.root,gtref),allow_pickle=False).astype(bool,copy=False) if gtref else None
            for j in range(2):
                r=records[i+j]
                method=r['method']
                historical=older[sequence,branch,method,str(frame_id)]
                t=labels[sequence,branch,method,frame_id]
                require(historical['frame_uid']==r['frame_uid'] and historical['rgb_sha256']==r['rgb']['sha256']
                    and t['truth']==gtref and bool(t['truth_evaluable'])==bool(gt['truth_evaluable']), 'Scoring identity mismatch')
                newref=r['candidate_mask']
                new=scores(unpack(root,newref),truth)
                original_iou=number(historical['iou'])
                require(original_iou==t['iou'] or (original_iou is not None and t['iou'] is not None and
                        abs(original_iou-t['iou'])<=1e-12),'Baseline score differs from independently sealed label roster')
                precomputed=px.get((method,str(frame_id))) if sequence=='CONTACT' else None
                old_centroid=(literal_eval(precomputed['pred_center_uv']) if precomputed and precomputed['pred_center_uv'] else [None,None])
                original={field:number(historical[key]) for field,key in (
                    ('iou','iou'),('fp_px','fp'),('fn_px','fn'),('tp_px','tp'),('precision','precision'),('recall','recall'),
                    ('area_px','pred_area_px'))}
                original.update(centroid_u=old_centroid[0],centroid_v=old_centroid[1])
                fu,fv=new['centroid_u'],new['centroid_v']
                next_delivery=records[i+2]['delivery_time_s'] if i+2<len(records) else tail
                holding=max(0.,min(next_delivery,r['source_time_s']+.20)-r['delivery_time_s'])
                transform=r.get('transform') or {}
                anchor_new=bool(r['accepted_anchor'])
                fix=fixed.get((sequence,branch,method,str(frame_id)),{})
                transform_ref=transform.get('transform_from_frame_id',r.get('reference_frame_id'))
                row=dict(sequence=sequence,branch=branch,method=method,frame_id=frame_id,frame_uid=r['frame_uid'],
                    source_step=r['source_step'],source_time_s=r['source_time_s'],delivery_step=r['delivery_step'],
                    delivery_time_s=r['delivery_time_s'],held_span_s=holding,next_delivery_time_s=next_delivery,
                    physical_source_group_id=meta['physical_source_group_id'],rollout_id=meta['rollout_id'],
                    initialization_group_id=meta['initialization_group_id'],parent_snapshot_id=meta['parent_snapshot_id'],
                    physical_contact_at_exposure=t['contact'],fov_truncated=t['clip'],full_projection_ratio=t['fov_coverage'],
                    truth_evaluable=bool(t['truth_evaluable']),truth_path=gtref['path'] if gtref else None,
                    truth_sha256=gtref['sha256'] if gtref else None,rgb_path=r['rgb']['path'],rgb_sha256=r['rgb']['sha256'],
                    old_mask_path=historical['candidate_path'],old_mask_sha256=historical['candidate_sha256'],
                    new_mask_path=newref['path'] if newref else None,new_mask_sha256=newref['sha256'] if newref else None,
                    old_candidate_present=bool(historical['candidate_sha256']),new_candidate_present=newref is not None,
                    old_label=label(original_iou,bool(historical['candidate_sha256'])),new_label=label(new['iou'],newref is not None),
                    old_q1_state=historical['q1_state'],old_q2_state=historical['q2_state'],
                    new_q1_state=r['q1_state'],new_q2_state=r['q2_state'],new_q1_reason=r['q1_reason'],
                    new_q2_reason=r.get('q2_reason') or (r.get('q2_features') or {}).get('reason'),
                    new_evidence_kind=r.get('evidence_kind'),
                    new_q1_current=bool(r.get('q1_is_new_observation') and r.get('q1_visual')),
                    new_q2_current=bool(r.get('q2_is_new_observation') and r.get('q2_visual')),
                    new_evidence_source_step=r.get('evidence_source_step'),new_evidence_delivery_step=r.get('evidence_delivery_step'),
                    anchor_frame_id=r.get('last_detector_frame_id'),anchor_newly_delivered=anchor_new,
                    last_detector_anchor_age_s=r.get('last_detector_anchor_age_s'), transform_from_frame_id=transform_ref,
                    fixed_iou=number(fix.get('fixed_iou')),fixed_scope=fix.get('method_scope'),
                    fixed_history_clip_possible=fix.get('history_clip_possible'),
                    fixed_v2_filter_history_coupled=fix.get('v2_filter_history_coupled'),
                    causal_centroid_du=fu-old_centroid[0] if fu is not None and old_centroid[0] is not None else None,
                    causal_centroid_dv=fv-old_centroid[1] if fv is not None and old_centroid[1] is not None else None,
                    causal_area_delta_px=new['area_px']-original['area_px'] if new['area_px'] is not None and original['area_px'] is not None else None,
                    **{f'old_{k}':v for k,v in original.items()},**{f'new_{k}':v for k,v in new.items()})
                require(not row['new_q1_current'] and not row['new_q2_current'] or
                    (row['new_evidence_source_step']==row['source_step'] and
                     row['new_evidence_delivery_step']==row['delivery_step'] and row['anchor_frame_id'] is not None),
                     'Fresh appearance is detached from actual exposure')
                groups[sequence,branch,method].append(row)
    require(sum(map(len,groups.values()))==4432,'Unexpected evaluation coverage')
    return groups


def transitions(groups):
    rows=[]
    for (sequence,branch,method),r in groups.items():
        tally=Counter((a['old_label'],a['new_label']) for a in r)
        for old in STATUS:
            denominator=sum(tally[old,new] for new in STATUS)
            for new in STATUS:
                count=tally[old,new]
                rows.append(dict(sequence=sequence,branch=branch,method=method,
                                 old_label=old,new_label=new,exposures=count,old_denominator=denominator,
                                 within_old_fraction=ratio(count,denominator)))
    return rows


def gate_metrics(groups):
    summary=[]
    for (sequence,branch,method),records in groups.items():
        for key,(rep,column) in POLICIES.items():
            total=Counter((x[rep+'_label'],x[column]) for x in records)
            label_counts=Counter(x[rep+'_label'] for x in records)
            states=Counter(x[column] for x in records)
            require(set(states)<= {'VALID','REJECTED','UNCERTAIN','UNKNOWN'},f'Undeclared gate states {states}')
            max_hold=0.
            chain=0.
            until=None
            for row in records:
                right=row['delivery_time_s']+row['held_span_s']
                if row[rep+'_label']=='BAD' and row[column]=='VALID':
                    if until is not None and abs(row['delivery_time_s']-until)>1e-8:
                        chain=0.
                    chain+=row['held_span_s']
                    max_hold=max(max_hold,chain)
                    until=right
                else:
                    chain=0.
                    until=None
            good, bad=label_counts['GOOD'],label_counts['BAD']
            good_accept,bad_accept=total['GOOD','VALID'],total['BAD','VALID']
            summary.append(dict(sequence=sequence,branch=branch,method=method,policy=key,exposures=len(records),
                good=good,bad=bad,absent=label_counts['NO_CANDIDATE'],unscored=label_counts['UNSCORED'],
                valid=states['VALID'],rejected=states['REJECTED'],unknown=states['UNKNOWN'],uncertain=states['UNCERTAIN'],
                good_accept=good_accept,bad_accept=bad_accept,bad_accept_fraction=ratio(bad_accept,bad),
                error_fraction_among_accepted=ratio(bad_accept,states['VALID']),good_retention=ratio(good_accept,good),
                good_withheld=good-good_accept,good_hard_rejected=total['GOOD','REJECTED'],
                good_uncertain_unknown=total['GOOD','UNKNOWN']+total['GOOD','UNCERTAIN'],
                longest_contiguous_bad_accept_s=round(max_hold,12)))
    return summary


def valid_tactile(message, deliveries, step, t, expiry):
    if not message['usable'] or not message['valid_nonzero']:
        return None
    received=deliveries[message['sample_id']]
    require(received['source_step']==message['sample_step'] and received['delivery_step']==message['delivery_step']
            and received['source_time_s']==message['sample_time_s'] and received['delivery_time_s']==message['delivery_time_s']
            and received['right']==message['right'] and received['left']==message['left']
            and received['valid_left']==message['valid_left'] and received['valid_right']==message['valid_right']
            and (message['valid_left'] and message['left']>0 or message['valid_right'] and message['right']>0)
            and message['sample_step']<=message['delivery_step']<=step
            and message['sample_time_s']<=message['delivery_time_s']<=t
            and 0<=round(t-message['sample_time_s'],12)<=expiry,'Illegal historical tactile delivery')
    return received


def contact_review(root, groups, archive, freeze):
    verified={}
    for r in freeze['measurement_references']:
        verified[r['path']]=archive.path(r['version'],r['path'],r['sha256'])
    decisions=list(jsonl(verified['raw/contact_attempt_001/decisions/coobservation_candidate.jsonl']))
    delivered=list(jsonl(verified['raw/contact_attempt_001/tactile/abstract_deliveries.jsonl']))
    deliveries={x['sample_id']:x for x in delivered}
    require(len(deliveries)==6747==len(delivered),'Historical tactile roster differs')
    maximum_age=json_obj(verified['configs/contact_policy.json'])['vision_diagnostic_max_age_s']
    expiry=json_obj(verified['configs/tactile_contact_protocol.json'])['expiry_s']
    require(maximum_age==.20 and expiry==.04,'Diagnostic time config changed')
    pairs=[]
    selected_samples=defaultdict(dict)
    windows=defaultdict(list)
    source=root/'results/baseline/causal_replay_rows.jsonl'
    old_records=keyed(list(jsonl(source)),('method','frame_id'))
    table_rows=[]
    for method in ('V1','V2'):
        entries=groups['CONTACT','nominal',method]
        delivery_steps=[r['delivery_step'] for r in entries]
        for i,d in enumerate(decisions):
            require(d['decision_index']==i,'Missing archived decision')
            step,t=d['source_step'],d['simulation_time_s']
            received=valid_tactile(d['sensed_tactile'],deliveries,step,t,expiry)
            if received is None:
                continue
            index=bisect_right(delivery_steps,step)-1
            if index<0:
                continue
            current=entries[index]
            frame_id=current['frame_id']
            delta_t=t-current['source_time_s']
            if not (current['source_time_s']<=current['delivery_time_s']<=t and 0<=delta_t<=maximum_age+1e-12):
                continue
            if current['physical_contact_at_exposure']:
                selected_samples[method,frame_id][received['sample_id']]=received
            next_t=decisions[i+1]['simulation_time_s'] if i+1<len(decisions) else t
            end=max(t,min(next_t,current['source_time_s']+maximum_age,received['source_time_s']+expiry))
            prior=old_records[method,frame_id]
            is_old_current=bool(prior['visual_valid'] and prior['is_new_observation'] and current['old_candidate_present'] and
                prior['evidence_source_step']==current['source_step'] and prior['evidence_delivery_step']==current['delivery_step'])
            for policy,(rep,column) in POLICIES.items():
                usable=(is_old_current if rep=='old' else current[f'new_{policy[-2:].lower()}_current']) and current[column]=='VALID'
                if not usable:
                    continue
                qualified=current[rep+'_label']=='GOOD' and current['physical_contact_at_exposure']
                windows[method,policy].append((t,end,frame_id,received['sample_id'],qualified))
                pairs.append(dict(method=method,policy=policy,decision_index=i,decision_step=step,
                    start_sim_s=t,end_sim_s=end,frame_id=frame_id,frame_uid=current['frame_uid'],
                    frame_source_step=current['source_step'],frame_delivery_step=current['delivery_step'],
                    abstract_sample_id=received['sample_id'],abstract_source_step=received['source_step'],
                    abstract_delivery_step=received['delivery_step'],right=received['right'],left=received['left'],
                    contact_sampled_qualified=qualified))
        for policy,(rep,column) in POLICIES.items():
            all_intervals=windows[method,policy]
            qualified=[(a,b,f,s) for a,b,f,s,good in all_intervals if good]
            merged=[]
            for a,b,_,_ in qualified:
                if merged and a <= merged[-1][1]+1e-8:
                    merged[-1][1]=max(merged[-1][1],b)
                else:
                    merged.append([a,b])
            ids=sorted({f for _,_,f,_ in qualified})
            table_rows.append(dict(method=method,policy=policy,
                contact_exposures=sum(r['physical_contact_at_exposure'] for r in entries),
                contact_good_candidates=sum(r['physical_contact_at_exposure'] and r[rep+'_label']=='GOOD' for r in entries),
                contact_good_gate_valid=sum(r['physical_contact_at_exposure'] and r[rep+'_label']=='GOOD' and r[column]=='VALID' for r in entries),
                any_visual_tactile_candidate_exposure_count=len({f for _,_,f,_,_ in all_intervals}),
                all_candidate_overlap_s=round(sum(b-a for a,b,_,_,_ in all_intervals),12),
                qualified_visual_tactile_exposure_count=len(ids),qualified_frames=ids,
                qualified_tactile_sample_count=len({s for _,_,_,s in qualified}),
                first_last_exposure_span_s=round(entries[ids[-1]]['source_time_s']-entries[ids[0]]['source_time_s'],12) if ids else None,
                qualified_total_s=round(sum(b-a for a,b in merged),12),
                longest_qualified_contiguous_s=round(max((b-a for a,b in merged),default=0.),12),
                clock_scope='archived simulation decision grid and original input delivery; new offline compute time excluded'))
    contacts=[]
    for method in ('V1','V2'):
        positive=[x for x in groups['CONTACT','nominal',method] if x['physical_contact_at_exposure']]
        require([x['frame_id'] for x in positive]==list(range(1000,1013)), 'Unexpected contact exposure roster')
        for row in positive:
            fid=row['frame_id']
            samples=sorted(selected_samples[method,fid].values(),key=lambda x:x['source_step'])
            by_policy={x['policy']:x for x in table_rows if x['method']==method}
            first=samples[0] if samples else {}
            contacts.append({**row,
                 'nonzero_tactile_sample_count':len(samples),
                 'nonzero_tactile_sample_ids':json.dumps([s['sample_id'] for s in samples],separators=(',',':')),
                 'first_tactile_sample_id':first.get('sample_id'),'first_tactile_source_step':first.get('source_step'),
                 'first_tactile_delivery_step':first.get('delivery_step'),
                 'first_tactile_source_time_s':first.get('source_time_s'),
                 'first_tactile_delivery_time_s':first.get('delivery_time_s'),
                 'first_tactile_left':first.get('left'),'first_tactile_right':first.get('right'),
                 **{p+'_qualified_coobs':fid in by_policy[p]['qualified_frames'] for p in POLICIES}})
    historical=json_obj(verified['results/coobs/coobservation_summary.json'])
    for result in (r for r in table_rows if r['policy']=='original_Q1'):
        require(result['qualified_visual_tactile_exposure_count']==historical['per_method'][result['method']]['verified_contact_sampled_exposures']
            and result['any_visual_tactile_candidate_exposure_count']==14 and
            abs(result['all_candidate_overlap_s']-.862)<1e-7,'Old contact ledger did not reconcile')
    return contacts,table_rows,pairs


def evaluate(root):
    frozen=json_obj(root/'configs/evaluation_protocol.json')
    require(frozen['iou_min']==MIN_IOU and frozen['status']=='FROZEN_BEFORE_NEW_CANDIDATE_SCORING','Changed scoring protocol')
    sealed, refs=load_sealed_runs(root)
    origin=json_obj(root/'audit/immutable_inputs.json')['quality03_version']
    fixed_path=root/'results/fixed_transform_comparison.csv'
    proof=json_obj(root/'results/fixed_transform_receipt.json')
    require(proof['status']=='FIXED_TRANSFORM_EVALUATED' and proof['output_csv_sha256']==digest(fixed_path),
            'Fixed-transform evidence does not match its receipt')
    fixed_records=list(csv_rows(fixed_path))
    fixed={(r.get('sequence','CONTACT'),r.get('branch',r.get('observation_branch','nominal')),r['method'],str(r['frame_id'])):r
           for r in fixed_records}
    require(len(fixed)==len(fixed_records),'Duplicate fixed-control evaluation')
    require(len(fixed)==2026,'Fixed-transform CONTACT roster incomplete')
    archive=SealedParents(root.parent)
    supervision=frozen['independent_legacy_masks']
    require(digest(root.parent/supervision['version']/'SHA256SUMS')==supervision['parent_SHA256SUMS_sha256'],
            'Historical supervision index changed')
    groups=collect_scored(root,sealed,archive,origin,fixed)
    rows=[r for group in groups.values() for r in group]
    ts=transitions(groups)
    gm=gate_metrics(groups)
    cx,co,pcs=contact_review(root,groups,archive,frozen)
    windows=[]
    for method in ('V1','V2'):
        for scope,(start,end) in {'full':[0,1012],**frozen['analysis_windows']}.items():
            entries=[r for r in groups['CONTACT','nominal',method] if start<=r['frame_id']<=end]
            item=dict(method=method,scope=scope,first_frame=start,last_frame=end,exposures=len(entries))
            for source in ('old','fixed','new'):
                values=[r[source+'_iou'] for r in entries if r[source+'_iou'] is not None]
                item.update({source+'_scored':len(values),source+'_good':sum(x>=MIN_IOU for x in values),
                             source+'_mean_iou':sum(values)/len(values) if values else None,
                             source+'_min_iou':min(values) if values else None,source+'_max_iou':max(values) if values else None})
            windows.append(item)
    files={
        'contact_interval_diagnostics.csv':windows,
        'causal_replay_per_frame.csv':rows,'original_good_bad_transition.csv':ts,
        'contact_13_frames_comparison.csv':cx,'gate_metrics_by_sequence.csv':gm,
        'coobs_archived_decision_intervals.csv':pcs,
    }
    for name, items in files.items():
        if items:
            table(root/'results'/name,items)
    write_json(root/'results/coobservation_summary.json',co)
    write_json(root/'results/scoring_receipt.json',dict(status='PASS',method_rows=len(rows),branches=len(sealed),
        contact_physical_exposures=len({r['frame_uid'] for r in cx}), distinct_rollouts=len({r['rollout_id'] for r in rows}),
        distinct_archived_source_groups=len({r['physical_source_group_id'] for r in rows}),new_independent_groups=0,
        evaluated_after_prediction_seals=True,frozen_protocol_sha256=digest(root/'configs/evaluation_protocol.json'),
        fixed_comparison_sha256=digest(fixed_path),causal_predictions=refs,old_archive=origin,
        outputs={p:digest(root/'results'/p) for p,x in files.items() if x},supervision='in-image visible masks only',
        new_simulation=0,new_detector=0,new_render=0))
    print('PASS',len(rows),'method-row scores and',len(cx),'contact method rows')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    evaluate(parser.parse_args().root.resolve(strict=True))
