"""Reconcile motion-veto candidates with independent sealed visibility and tactile records."""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import json
from pathlib import Path

import numpy as np

from evaluate_known_regressions import table, truth_metadata
from regression_inputs import CONTACT, SealedParents, csv_rows, digest, json_obj, jsonl, keyed, require
from score_mask_prop import (
    MIN_IOU, canonical_file, label, load_sealed_runs, number, ratio, scores, transitions,
    unpack, valid_tactile, write_json,
)

POLICIES={
    'baseline_Q1':('old','old_q1_state'),
    'baseline_Q2':('old','old_q2_state'),
    'causal_Q1':('new','new_q1_state'),
    'causal_Q2':('new','new_q2_state'),
}

AREA_FIELDS=('iou','fp_px','fn_px','tp_px','precision','recall','area_px','centroid_u','centroid_v')
WINDOWS={'whole':(0,1012),'good_late_control':(940,963),'last49':(964,1012),'contact':(1000,1012)}
REPLAY_BASE='predictions/motion_baseline/CONTACT__nominal/causal_rows.jsonl'


def contact_review(root, groups, archive, freeze):
    verified={r['path']:archive.path(r['version'],r['path'],r['sha256'])
              for r in freeze['measurement_references']}
    decisions=list(jsonl(verified['raw/contact_attempt_001/decisions/coobservation_candidate.jsonl']))
    delivered=list(jsonl(verified['raw/contact_attempt_001/tactile/abstract_deliveries.jsonl']))
    deliveries={x['sample_id']:x for x in delivered}
    require(len(deliveries)==6747==len(delivered),'Historical tactile roster differs')
    maximum_age=json_obj(verified['configs/contact_policy.json'])['vision_diagnostic_max_age_s']
    expiry=json_obj(verified['configs/tactile_contact_protocol.json'])['expiry_s']
    require(maximum_age==.20 and expiry==.04,'Diagnostic time config changed')
    baseline=keyed(list(jsonl(root/REPLAY_BASE)),('method','frame_id'))
    windows=defaultdict(list)
    tactile=defaultdict(dict)
    pairs=[]
    summaries=[]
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
            r=entries[index]
            fid=r['frame_id']
            age=t-r['source_time_s']
            if not (r['source_time_s']<=r['delivery_time_s']<=t and 0<=age<=maximum_age+1e-12):
                continue
            if r['physical_contact_at_exposure']:
                tactile[method,fid][received['sample_id']]=received
            next_t=decisions[i+1]['simulation_time_s'] if i+1<len(decisions) else t
            end=max(t,min(next_t,r['source_time_s']+maximum_age,received['source_time_s']+expiry))
            b=baseline[method,fid]
            old_current=bool(b['visual_valid'] and b['is_new_observation'] and r['old_candidate_present'] and
                  b['evidence_source_step']==r['source_step'] and b['evidence_delivery_step']==r['delivery_step'])
            for policy,(source,col) in POLICIES.items():
                current=old_current if source=='old' else r[f'new_{policy[-2:].lower()}_current']
                if not current or r[col]!='VALID':
                    continue
                good=r[source+'_label']=='GOOD' and r['physical_contact_at_exposure']
                sample=received['sample_id']
                windows[method,policy].append((t,end,fid,sample,good))
                pairs.append(dict(method=method,policy=policy,decision_index=i,decision_step=step,start_sim_s=t,end_sim_s=end,
                    frame_id=fid,frame_uid=r['frame_uid'],frame_source_step=r['source_step'],frame_delivery_step=r['delivery_step'],
                    abstract_sample_id=sample,abstract_source_step=received['source_step'],abstract_delivery_step=received['delivery_step'],
                    left=received['left'],right=received['right'],contact_sampled_qualified=good))
        contacts=[r for r in entries if r['physical_contact_at_exposure']]
        require([r['frame_id'] for r in contacts]==list(range(1000,1013)),'Main contact roster changed')
        for policy,(source,col) in POLICIES.items():
            intervals=windows[method,policy]
            qualified=[(a,b,f,s) for a,b,f,s,good in intervals if good]
            merged=[]
            for a,b,_,_ in qualified:
                if merged and a<=merged[-1][1]+1e-8:
                    merged[-1][1]=max(merged[-1][1],b)
                else:
                    merged.append([a,b])
            ids=sorted({f for _,_,f,_ in qualified})
            summaries.append(dict(method=method,policy=policy,contact_exposures=len(contacts),
                 contact_candidate_count=sum(r[source+'_candidate_present'] for r in contacts),
                 contact_candidates_gate_accepted=sum(r[source+'_candidate_present'] and r[col]=='VALID' for r in contacts),
                 contact_good_candidates=sum(r[source+'_label']=='GOOD' for r in contacts),
                 contact_good_gate_valid=sum(r[source+'_label']=='GOOD' and r[col]=='VALID' for r in contacts),
                 any_visual_tactile_candidate_exposure_count=len({f for _,_,f,_,_ in intervals}),
                 all_candidate_overlap_s=round(sum(b-a for a,b,_,_,_ in intervals),12),
                 qualified_visual_tactile_exposure_count=len(ids),qualified_frames=ids,
                 qualified_tactile_sample_count=len({s for _,_,_,s in qualified}),
                 first_last_exposure_span_s=round(entries[ids[-1]]['source_time_s']-entries[ids[0]]['source_time_s'],12) if ids else None,
                 qualified_total_s=round(sum(b-a for a,b in merged),12),
                 longest_qualified_contiguous_s=round(max((b-a for a,b in merged),default=0.),12),
                 clock_scope='archived simulation decision grid, input delivery; new offline processing wall clocks kept separate'))
    specials=[]
    by_policy={(r['method'],r['policy']):r for r in summaries}
    for method in ('V1','V2'):
        for r in groups['CONTACT','nominal',method][1000:1013]:
            fid=r['frame_id']
            samples=sorted(tactile[method,fid].values(),key=lambda x:x['source_step'])
            head=samples[0] if samples else {}
            specials.append({**r,'nonzero_tactile_sample_count':len(samples),
                'nonzero_tactile_sample_ids':json.dumps([s['sample_id'] for s in samples],separators=(',',':')),
                'first_tactile_sample_id':head.get('sample_id'),'first_tactile_source_step':head.get('source_step'),
                'first_tactile_delivery_step':head.get('delivery_step'),'first_tactile_source_time_s':head.get('source_time_s'),
                'first_tactile_delivery_time_s':head.get('delivery_time_s'),
                'first_tactile_left':head.get('left'),'first_tactile_right':head.get('right'),
                **{p+'_qualified_coobs':fid in by_policy[method,p]['qualified_frames'] for p in POLICIES}})
    for r in summaries:
        if r['policy'].startswith('baseline_'):
            require(r['contact_candidates_gate_accepted']==13 and r['contact_good_gate_valid']==0 and
                    r['qualified_visual_tactile_exposure_count']==0 and abs(r['all_candidate_overlap_s']-.862)<1e-7,
                    'MASK-PROP contact baseline failed reconciliation')
    return specials,summaries,pairs


def summarize_gates(groups):
    output=[]
    for (sequence,branch,method),entries in groups.items():
        for policy,(source,column) in POLICIES.items():
            t=Counter((r[source+'_label'],r[column]) for r in entries)
            labels=Counter(r[source+'_label'] for r in entries)
            picks=Counter(r[column] for r in entries)
            require(set(picks)<= {'VALID','UNCERTAIN','UNKNOWN','REJECTED'},'Unknown gate state')
            bad_span=cur=0.
            previous_end=None
            for r in entries:
                if r[source+'_label']=='BAD' and r[column]=='VALID':
                    if previous_end is None or abs(r['delivery_time_s']-previous_end)>1e-8:
                        cur=0.
                    cur+=r['held_span_s']
                    previous_end=r['delivery_time_s']+r['held_span_s']
                    bad_span=max(cur,bad_span)
                else:
                    cur=0.
                    previous_end=None
            good,bad=labels['GOOD'],labels['BAD']
            valid_good,valid_bad=t['GOOD','VALID'],t['BAD','VALID']
            contact=[r for r in entries if r['physical_contact_at_exposure']]
            output.append(dict(sequence=sequence,branch=branch,method=method,policy=policy,exposures=len(entries),
                good=good,bad=bad,absent=labels['NO_CANDIDATE'],unscored=labels['UNSCORED'],
                valid=picks['VALID'],rejected=picks['REJECTED'],unknown=picks['UNKNOWN'],uncertain=picks['UNCERTAIN'],
                good_accept=valid_good,bad_accept=valid_bad,bad_accept_fraction=ratio(valid_bad,bad),
                error_fraction_among_accepted=ratio(valid_bad,picks['VALID']),good_retention=ratio(valid_good,good),
                good_withheld=good-valid_good,good_hard_rejected=t['GOOD','REJECTED'],
                good_uncertain_unknown=t['GOOD','UNKNOWN']+t['GOOD','UNCERTAIN'],
                longest_contiguous_bad_accept_s=round(bad_span,12),
                contact_exposures=len(contact),
                contact_candidates_accepted=sum(r[source+'_candidate_present'] and r[column]=='VALID' for r in contact),
                contact_qualified_accepted=sum(r[source+'_label']=='GOOD' and r[column]=='VALID' for r in contact)))
    return output


def compare_windows(groups):
    rows=[]
    for method in ('V1','V2'):
        for name,(a,b) in WINDOWS.items():
            frames=[r for r in groups['CONTACT','nominal',method] if a<=r['frame_id']<=b]
            item=dict(method=method,scope=name,first_frame=a,last_frame=b,exposures=len(frames))
            for source in ('old','fixed','new'):
                good=sum(r[source+'_iou'] is not None and r[source+'_iou']>=MIN_IOU for r in frames)
                item[source+'_good']=good
                for field in ('iou','fp_px','fn_px'):
                    x=[r[source+'_'+field] for r in frames if r[source+'_'+field] is not None]
                    item[source+'_scored_'+field]=len(x)
                    item[source+'_mean_'+field]=sum(x)/len(x) if x else None
                    if field=='iou':
                        item[source+'_min_iou']=min(x) if x else None
                        item[source+'_max_iou']=max(x) if x else None
            rows.append(item)
    return rows


def assemble(root, sealed, reader, previous, fixed, diagnostic):
    base_rows=keyed(list(csv_rows(previous)),('sequence','branch','method','frame_id'))
    labels=truth_metadata(reader)
    groups=defaultdict(list)
    for (seq,branch),(meta,out) in sealed.items():
        for i in range(0,len(out),2):
            frame=out[i]['frame_id']
            gt=labels[seq,branch,'V1',frame]['truth']
            truth=np.load(canonical_file(reader.root,gt),allow_pickle=False).astype(bool,copy=False) if gt else None
            next_t=out[i+2]['delivery_time_s'] if i+2<len(out) else meta['terminal_time_s']
            for r in out[i:i+2]:
                method=r['method']
                d=base_rows[seq,branch,method,str(frame)]
                require(d['frame_uid']==r['frame_uid'] and d['rgb_sha256']==r['rgb']['sha256'] and
                        d['truth_sha256']==(gt['sha256'] if gt else ''),'Core exposure pairing differs')
                f=fixed.get((seq,branch,method,str(frame)),{})
                nref=r['candidate_mask']
                data=scores(unpack(root,nref),truth)
                old={k:number(d['new_'+k]) for k in AREA_FIELDS}
                orig={k:number(d['old_'+k]) for k in ('iou','fp_px','fn_px')}
                transform=r.get('transform') or {}
                diag=diagnostic[seq,branch,method,frame]
                fit=diag['fit']
                age=float(r['source_time_s'])
                contact=d['physical_contact_at_exposure']=='True'
                row=dict(sequence=seq,branch=branch,method=method,frame_id=frame,frame_uid=r['frame_uid'],
                    source_step=r['source_step'],source_time_s=age,delivery_step=r['delivery_step'],delivery_time_s=r['delivery_time_s'],
                    held_span_s=max(0.,min(next_t,age+.2)-r['delivery_time_s']),next_delivery_time_s=next_t,
                    physical_source_group_id=meta['physical_source_group_id'],rollout_id=meta['rollout_id'],
                    initialization_group_id=meta['initialization_group_id'],parent_snapshot_id=meta['parent_snapshot_id'],
                    physical_contact_at_exposure=contact,rgb_path=r['rgb']['path'],rgb_sha256=r['rgb']['sha256'],
                    truth_path=gt['path'] if gt else None,truth_sha256=gt['sha256'] if gt else None,
                    fov_truncated=d['fov_truncated'],full_projection_ratio=number(d['full_projection_ratio']),
                    old_mask_path=d['new_mask_path'],old_mask_sha256=d['new_mask_sha256'],
                    new_mask_path=nref['path'] if nref else None,new_mask_sha256=nref['sha256'] if nref else None,
                    old_candidate_present=d['new_candidate_present']=='True',new_candidate_present=nref is not None,
                    old_label=d['new_label'],new_label=label(data['iou'],nref is not None),
                    historical_recursive_label=d['old_label'],historical_recursive_iou=orig['iou'],
                    old_q1_state=d['new_q1_state'],old_q2_state=d['new_q2_state'],
                    new_q1_state=r['q1_state'],new_q2_state=r['q2_state'],new_q1_reason=r['q1_reason'],
                    new_q2_reason=r.get('q2_reason') or r.get('q2_features',{}).get('reason'),
                    new_q1_current=bool(r['q1_is_new_observation'] and r['q1_visual']),
                    new_q2_current=bool(r['q2_is_new_observation'] and r['q2_visual']),
                    new_evidence_source_step=r.get('evidence_source_step'),new_evidence_delivery_step=r.get('evidence_delivery_step'),
                    anchor_frame_id=r.get('last_detector_frame_id'),anchor_newly_delivered=bool(r['accepted_anchor']),
                    old_last_anchor_from_parent=d['anchor_frame_id'],
                    old_area_px=old['area_px'],new_area_px=data['area_px'],
                    fixed_iou=number(f.get('a1_iou')),fixed_fp_px=number(f.get('a1_fp')),fixed_fn_px=number(f.get('a1_fn')),
                    fixed_a0_iou=number(f.get('a0_iou')),fixed_n_pool=f.get('n_pool'),fixed_n_retained=f.get('n_retained'),
                    fixed_a0_failure=f.get('a0_failure'),fixed_a1_failure=f.get('a1_failure'),
                    fixed_a0_step_scale=number(f.get('a0_single_scale')),fixed_a1_step_scale=number(f.get('a1_single_scale')),
                    fixed_a0_cumulative_scale=number(f.get('a0_cumulative_scale')),fixed_a1_cumulative_scale=number(f.get('a1_cumulative_scale')),
                    fixed_a0_retained_old_hull_px2=number(f.get('a0_px_hull_src')),
                    fixed_a1_retained_old_hull_px2=number(f.get('a1_px_hull_src')),
                    causal_old_pool_span_xy_px=json.dumps((fit.get('old_pool_spread') or {}).get('span_xy_px')),
                    causal_new_pool_span_xy_px=json.dumps((fit.get('new_pool_spread') or {}).get('span_xy_px')),
                    causal_old_fit_span_xy_px=json.dumps((fit.get('old_fit_spread') or {}).get('span_xy_px')),
                    causal_new_fit_span_xy_px=json.dumps((fit.get('new_fit_spread') or {}).get('span_xy_px')),
                    causal_old_pool_convex_hull_px2=(fit.get('old_pool_spread') or {}).get('convex_hull_area_px2'),
                    causal_new_pool_convex_hull_px2=(fit.get('new_pool_spread') or {}).get('convex_hull_area_px2'),
                    causal_old_fit_convex_hull_px2=(fit.get('old_fit_spread') or {}).get('convex_hull_area_px2'),
                    causal_new_fit_convex_hull_px2=(fit.get('new_fit_spread') or {}).get('convex_hull_area_px2'),
                    causal_fit_invoked=fit['fit_invoked'],causal_inliers=fit.get('accepted_inlier_count'),
                    causal_appearance_reference_status=diag.get('appearance_reference_status'),
                    causal_n_pool=fit['pool_count'],causal_n_retained=fit['retained_count'],
                    causal_reference_frame_id=transform.get('transform_from_frame_id'),
                    causal_H_json=json.dumps(transform.get('H_reference_to_current'),separators=(',',':')),
                    causal_C_json=json.dumps(transform.get('C_anchor_to_current'),separators=(',',':')),
                    causal_step_scale=affine_scale(transform.get('H_reference_to_current')),
                    causal_cumulative_scale=affine_scale(transform.get('C_anchor_to_current')),
                    causal_fit_status=r.get('visual_quality_status'),causal_failure_reason=r.get('visual_reject_reason'),
                    **{f'old_{k}':v for k,v in old.items() if k!='area_px'},
                    **{f'new_{k}':v for k,v in data.items() if k!='area_px'})
                require(not (row['new_q1_current'] or row['new_q2_current']) or
                        (row['new_evidence_source_step']==r['source_step'] and row['new_evidence_delivery_step']==r['delivery_step']
                          and row['anchor_frame_id'] is not None),'Fresh visual evidence detached from current exposure')
                groups[seq,branch,method].append(row)
    require(sum(map(len,groups.values()))==4432,'Complete archived row count')
    return groups


def affine_scale(matrix):
    if matrix is None:
        return None
    m=np.asarray(matrix)[:2,:2]
    value=float(np.linalg.det(m))
    return value**.5 if value>0 else None


def diagnostic_join(root):
    output={}
    for folder in sorted((root/'predictions/causal').glob('*')):
        if 'prefix' in folder.name:
            continue
        path=folder/'motion_matches.jsonl'
        proof=json_obj(folder/'causal_replay_receipt.json')
        require(proof['status']=='PASS' and digest(path)==proof['motion_matches_sha256'],
                'Unsealed match diagnostics: '+str(path))
        seq,branch=folder.name.split('__',1)
        for r in jsonl(path):
            frame=r.get('frame_id',r.get('current_frame_id'))
            key=seq,branch,r['method'],frame
            require(key not in output and 0<=r['fit']['retained_count']<=r['fit']['pool_count'],'Invalid match receipt')
            output[key]=r
    return output


def evaluate(root):
    config=json_obj(root/'configs/motion_evaluation_protocol.json')
    require(config['iou_min']==MIN_IOU and config['status']=='FROZEN_BEFORE_CANDIDATE_SCORING','Revised scoring rules')
    sealed,refs=load_sealed_runs(root)
    fixed_path=root/'results/fixed_pool_motion_comparison.csv'
    fixed_receipt=json_obj(root/'results/fixed_pool_motion_receipt.json')
    require(fixed_receipt['status']=='PASS' and digest(fixed_path)==fixed_receipt['result_sha256'][fixed_path.name],
            'Unsealed fixed-pool scores')
    fixed_list=list(csv_rows(fixed_path))
    require(len(fixed_list)==2026,'Fixed-pool coverage differs')
    fixed=keyed(fixed_list,('sequence','branch','method','frame_id'))
    source=json_obj(root/'audit/motion_parent_sources.json')
    base=json_obj(root/'results/baseline_reproduction.json')
    require(base['status']=='PASS','Incomplete baseline recovery')
    reader=SealedParents(root.parent)
    prior_key='results/causal_replay_per_frame.csv'
    prior=reader.path(source['mask_prop_version'],prior_key,source['parent_result_bindings'][prior_key])
    previous_proto=json_obj(root/'configs/evaluation_protocol.json')
    groups=assemble(root,sealed,reader,prior,fixed,diagnostic_join(root))
    contact,co,pairs=contact_review(root,groups,reader,previous_proto)
    frame_rows=[r for group in groups.values() for r in group]
    changes=transitions(groups)
    for m in ('V1','V2'):
        g=groups['CONTACT','nominal',m]
        c=Counter(r['old_label'] for r in g)
        require(c=={'GOOD':964,'BAD':49},'Wrong primary baseline')
    tables={'causal_replay_per_frame.csv':frame_rows,'good964_bad49_transition.csv':changes,
        'contact_13_frames_comparison.csv':contact,'gate_metrics_by_sequence.csv':summarize_gates(groups),
        'focus_window_diagnostics.csv':compare_windows(groups),'coobs_archived_decision_intervals.csv':pairs}
    for name,rs in tables.items():
        if rs:
            table(root/'results'/name,rs)
    write_json(root/'results/coobservation_summary.json',co)
    write_json(root/'results/scoring_receipt.json',dict(status='PASS',exposure_method_rows=len(frame_rows),
          contact_method_rows=len(contact),branches=len(sealed),archived_rollouts=len({r['rollout_id'] for r in frame_rows}),
          archived_physical_source_ids=len({r['physical_source_group_id'] for r in frame_rows}),new_source_groups=0,
          original_nominal_baseline='MASK-PROP-01',original_baseline_good=964,original_baseline_bad=49,
          sealed_causal_rows=refs,protocol_sha256=digest(root/'configs/motion_evaluation_protocol.json'),
          fixed_comparison_sha256=digest(fixed_path),
          output_sha256={n:digest(root/'results'/n) for n,rs in tables.items() if rs},
          pose_reference_scope='see independent motion evaluation receipt',new_simulation=0,new_yolo=0))
    print('PASS',len(frame_rows),'exposure method rows;',len(contact),'contact method rows')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    evaluate(p.parse_args().root.resolve(strict=True))
