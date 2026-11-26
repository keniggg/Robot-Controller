"""Score sealed recovery predictions, region provenance, and archived tactile co-observation."""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import hashlib
import io
import json
from pathlib import Path

import numpy as np

from evaluate_known_regressions import table, truth_metadata
from regression_inputs import CONTACT, SEQUENCES, SealedParents, csv_rows, digest, json_obj, jsonl, keyed, require
from score_mask_prop import canonical_file, label, ratio, scores, valid_tactile, write_json


ARMS=('M0','M1','M2','M3','M4')
GATES=('q1','q2')
SOURCE_LABELS=('R1','R2','R3','UNKNOWN')
WINDOWS={'whole':(0,1012),'original_bad49':(964,1012),'contact13':(1000,1012)}
ASSET_KEYS=('base','appearance','geometry','joint','unknown','search')
BASIC_KEYS=('frame_id','frame_uid','source_step','source_time_s','delivery_step','delivery_time_s','rgb','depth','support','accepted_anchor')


def freeze_runs(root):
    p=root/'configs/regression_observations'
    registry=json_obj(p/'observation_input_seal.json')
    refs={}
    branches={}
    for sequence,branch in SEQUENCES:
        name=f'{sequence}__{branch}'
        folder=root/'predictions/recovery'/name
        receipt=folder/'receipt.json'
        log=folder/'rows.jsonl'
        proof=json_obj(receipt)
        require(proof['status']=='PASS' and proof['supervision_loaded'] is False
                and digest(log)==proof['rows_sha256'],'Recovery output was not sealed')
        roster=p/(name+'.json')
        require(digest(roster)==registry['files'][roster.name],'Roster changed')
        obs=json_obj(roster)
        frames=obs['frames']
        observed=list(jsonl(log))
        require(2*len(frames)==len(observed)==proof['method_rows'] and len(frames)==proof['exposures'],
                'Recovery frame coverage mismatch')
        for fid,pair in enumerate(zip(observed[::2],observed[1::2])):
            frame=frames[fid]
            for method,row in zip(('V1','V2'),pair):
                require((row['sequence'],row['observation_branch'],row['method'])==(sequence,branch,method),
                        'Recovery output wrong source or method')
                require(set(row['arms'])==set(ARMS) and all(row[k]==frame[k] for k in BASIC_KEYS),
                        'Recovery output did not preserve sealed sensor identity')
                require(row['source_step']<=row['delivery_step'] and row['source_time_s']<=row['delivery_time_s'],
                        'Noncausal input clock')
        refs[name]=dict(receipt_path=receipt.relative_to(root).as_posix(),receipt_sha256=digest(receipt),rows_sha256=digest(log))
        branches[sequence,branch]=dict(metadata=obs['metadata'],rows=observed)
    require(len(branches)==9,'Missing archived replay branches')
    return branches,refs


def npy_digest(mask):
    file=io.BytesIO()
    np.save(file,mask,allow_pickle=False)
    return hashlib.sha256(file.getvalue()).hexdigest()


def radii(image,truth):
    return float(np.hypot(image[0]-truth[0],image[1]-truth[1])) if image[0] is not None and truth[0] is not None else None


def truth_center(mask):
    if mask is None or not np.any(mask):
        return (None,None)
    y,x=np.nonzero(mask)
    return float(x.mean()),float(y.mean())


def assets(root,ref,shape):
    with np.load(canonical_file(root,ref),allow_pickle=False) as z:
        rec={name:z[name] for name in ASSET_KEYS}
    require(all(m.shape==shape and m.dtype==np.bool_ for m in rec.values()),'Recovery raster geometry')
    require(not np.any(rec['base'] & rec['search']),'Search intersects base')
    require(not np.any((rec['appearance']|rec['geometry']) & ~rec['search']),'Support left bounded search')
    require(np.array_equal(rec['joint'],rec['appearance'] & rec['geometry'])
            and np.array_equal(rec['unknown'],rec['search'] & ~rec['joint']), 'Recovery intersection or unknown altered')
    return rec


def arm_mask(mask,rec,arm):
    if arm=='M4':
        return None
    candidate=mask if arm=='M0' else mask|rec[dict(M1='appearance',M2='geometry',M3='joint')[arm]]
    return candidate if candidate.any() else None


def source_index(root):
    p=root/'results/region_source_by_frame.csv'
    seal=json_obj(root/'supervision/region_source_seal.json')
    require(seal['status']=='PASS' and seal['classification_count']==1013 and digest(p)==seal['source_table_sha256'],
            'Unsealed source provenance')
    data=list(csv_rows(p))
    require(all(r['classification_map_sha256']==seal['rasters'][r['classification_map_path']] for r in data),
            'Source map outside independent provenance seal')
    require(len(data)==2026, 'Source audit method coverage')
    return keyed(data,('method','frame_id'))


def source_raster(root,idx,method,frame,base,gt):
    ref=idx[method,str(frame)]
    p=canonical_file(root,{'path':ref['classification_map_path'],'sha256':ref['classification_map_sha256']})
    with np.load(p,allow_pickle=False) as z:
        item=z[method]
    require(item.ndim==2 and item.dtype==np.uint8 and np.array_equal(item>0,gt & ~base) and not (item>4).any(),
            'Provenance must classify exactly the baseline visible false negatives')
    for i,name in enumerate(SOURCE_LABELS,1):
        column=name+'_px' if name!='UNKNOWN' else 'unknown_px'
        require(int(ref[column])==int(np.count_nonzero(item==i)), 'Provenance count differs')
    return item,ref


def source_fields(region,added):
    data={}
    for i,key in enumerate(SOURCE_LABELS,1):
        support=region==i if region is not None else None
        name=key.lower()
        data[name+'_total_px']=int(np.count_nonzero(support)) if support is not None else None
        data[name+'_recovered_px']=int(np.count_nonzero(added & support)) if support is not None and added is not None else None
    return data


def packed(mask):
    return np.packbits(mask.ravel())


def score_all(root,archived,reader,old,source):
    groups=defaultdict(list)
    evidence=root/'supervision/evaluation_errors'
    evidence.mkdir(exist_ok=False)
    gt=truth_metadata(reader)
    for (sequence,branch),batch in archived.items():
        meta,rows=batch['metadata'],batch['rows']
        out=evidence/f'{sequence}__{branch}'
        out.mkdir()
        previous_delivery=None
        for i in range(0,len(rows),2):
            frame=rows[i]['frame_id']
            sup=gt[sequence,branch,'V1',frame]
            t=sup['truth']
            truth=np.load(canonical_file(reader.root,t),allow_pickle=False).astype(bool,copy=False) if t else None
            raster_shape=tuple(truth.shape) if truth is not None else None
            require(raster_shape is not None,'No sealed visible score raster')
            center=truth_center(truth)
            frame_result=[]
            error_storage={'raster_shape':np.asarray(raster_shape,dtype=np.int64)}
            current=rows[i]['delivery_time_s']
            require(previous_delivery is None or current>=previous_delivery,'Decreasing archive time')
            previous_delivery=current
            next_t=rows[i+2]['delivery_time_s'] if i+2<len(rows) else meta['terminal_time_s']
            for replay in rows[i:i+2]:
                method=replay['method']
                score=old[sequence,branch,method,str(frame)]
                require(score['frame_uid']==replay['frame_uid'] and score['rgb_sha256']==replay['rgb']['sha256'] and
                        score['truth_sha256']==t['sha256'] and gt[sequence,branch,method,frame]['truth']==t,
                        'Paired parent scoring identity mismatch')
                rec=assets(root,replay['asset'],raster_shape)
                base=rec['base']
                region,regref=source_raster(root,source,method,frame,base,truth) if sequence=='CONTACT' else (None,{})
                orig=replay['arms']['M0']
                require((orig['candidate_mask_sha256'] or '')==score['new_mask_sha256'] and
                        orig['q1_state']==score['new_q1_state'] and orig['q2_state']==score['new_q2_state'],
                        'M0 does not match frozen baseline')
                for arm in ARMS:
                    state=replay['arms'][arm]
                    raw_mask=arm_mask(base,rec,arm)
                    derived=scores(raw_mask,truth)
                    require(state['candidate_present']==(raw_mask is not None),'Disagreement on candidate existence')
                    require(not state['candidate_present'] or
                            (npy_digest(raw_mask)==state['candidate_mask_sha256'] and int(raw_mask.sum())==state['predicted_area_px']),
                            'Sealed arm raster hash or area differs from exact union')
                    if arm=='M4':
                        require(state['q1_state']==state['q2_state']=='REJECTED','All-reject branch admitted a candidate')
                    if arm=='M0':
                        expected=float(score['new_iou']) if score['new_iou'] else None
                        require(derived['iou']==expected or (derived['iou'] is not None and expected is not None
                                and abs(derived['iou']-expected)<1e-12),'Independent baseline pixel check')
                    if raw_mask is None:
                        add=None
                    else:
                        add=raw_mask & ~base
                        error_storage[f'{method}_{arm}_fp']=packed(raw_mask & ~truth)
                        error_storage[f'{method}_{arm}_fn']=packed(truth & ~raw_mask)
                        if arm=='M3' and region is not None:
                            for number,source_class in enumerate(SOURCE_LABELS,1):
                                error_storage[f'{method}_{arm}_{source_class}']=packed(add & (region==number))
                        if arm=='M3':
                            error_storage[f'{method}_{arm}_addition_fp']=packed(add & ~truth)
                    row=dict(sequence=sequence,branch=branch,method=method,arm=arm,frame_id=frame,frame_uid=replay['frame_uid'],
                        source_step=replay['source_step'],source_time_s=replay['source_time_s'],delivery_step=replay['delivery_step'],
                        delivery_time_s=current,next_delivery_time_s=next_t,
                        held_span_s=max(0.,min(next_t,replay['source_time_s']+.20)-current),
                        physical_contact_at_exposure=sup['contact'],rollout_id=meta['rollout_id'],
                        physical_source_group_id=meta['physical_source_group_id'],initialization_group_id=meta['initialization_group_id'],
                        candidate_present=raw_mask is not None,candidate_status=label(derived['iou'],raw_mask is not None),
                        baseline_label=score['new_label'],baseline_iou=float(score['new_iou']) if score['new_iou'] else None,
                        anchor_newly_delivered=bool(replay['accepted_anchor']),
                        anchor_frame_id=score['anchor_frame_id'],base_mask_sha256=orig['candidate_mask_sha256'],
                        candidate_mask_sha256=state['candidate_mask_sha256'],rgb_path=replay['rgb']['path'],rgb_sha256=replay['rgb']['sha256'],
                        depth_path=replay['depth']['path'],depth_sha256=replay['depth']['sha256'],
                        truth_path=t['path'],truth_sha256=t['sha256'],full_projection_ratio=sup['fov_coverage'],
                        arm_asset_path=replay['asset']['path'],arm_asset_sha256=replay['asset']['sha256'],
                        provenance_path=regref.get('classification_map_path'),provenance_sha256=regref.get('classification_map_sha256'),
                        tp_px=derived['tp_px'],fp_px=derived['fp_px'],fn_px=derived['fn_px'],iou=derived['iou'],
                        precision=derived['precision'],recall=derived['recall'],pred_area_px=derived['area_px'],
                        truth_area_px=int(truth.sum()),centroid_u=derived['centroid_u'],centroid_v=derived['centroid_v'],
                        truth_centroid_u=center[0],truth_centroid_v=center[1],
                        centroid_error_px=radii((derived['centroid_u'],derived['centroid_v']),center),
                        addition_px=int(add.sum()) if add is not None else None,
                        addition_tp_px=int(np.count_nonzero(add & truth)) if add is not None else None,
                        addition_fp_px=int(np.count_nonzero(add & ~truth)) if add is not None else None,
                        search_px=int(rec['search'].sum()),appearance_px=int(rec['appearance'].sum()),
                        geometry_px=int(rec['geometry'].sum()),joint_px=int(rec['joint'].sum()),
                        unknown_search_px=int(rec['unknown'].sum()),
                        **{k:state.get(k) for g in GATES for k in (g+'_state',g+'_reason',g+'_available',g+'_is_new_observation')},
                        evidence_source_step=state.get('evidence_source_step',replay['tracker'].get('evidence_source_step')),
                        evidence_delivery_step=state.get('evidence_delivery_step',replay['tracker'].get('evidence_delivery_step')),
                        **source_fields(region,add))
                    if arm!='M4' and region is not None and add is not None:
                        require(row['addition_tp_px']==sum(row[key.lower()+'_recovered_px'] for key in SOURCE_LABELS),
                                'Recovered visible true positive outside baseline FN class universe')
                    frame_result.append(row)
            p=out/f'{frame:06d}.npz'
            np.savez_compressed(p,**error_storage)
            for row in frame_result:
                row.update(error_map_path=p.relative_to(root).as_posix(),error_map_sha256=None)
                groups[sequence,branch,row['method'],row['arm']].append(row)
            payload=digest(p)
            for row in frame_result:
                row['error_map_sha256']=payload
    return groups


def metric_tables(groups):
    gates,trans,coverage=[],[],[]
    origin_labels=('GOOD','BAD','NO_CANDIDATE','UNSCORED')
    for (sequence,branch,method,arm),rows in groups.items():
        key=dict(sequence=sequence,branch=branch,method=method,arm=arm)
        census=Counter(r['candidate_status'] for r in rows)
        cross=Counter((r['baseline_label'],r['candidate_status']) for r in rows)
        for before in origin_labels:
            for after in origin_labels:
                total=sum(cross[before,k] for k in origin_labels)
                trans.append(dict(**key,baseline_label=before,candidate_status=after,exposures=cross[before,after],
                                  baseline_denominator=total))
        for gate in GATES:
            g=gate+'_state'
            states=Counter(r[g] for r in rows)
            require(set(states)<= {'VALID','REJECTED','UNKNOWN','UNCERTAIN'},'Undeclared gate value')
            mixed=Counter((r['candidate_status'],r[g]) for r in rows)
            last=None
            length=highest=0.
            for r in rows:
                if r['candidate_status']=='BAD' and r[g]=='VALID':
                    if last is None or abs(r['delivery_time_s']-last)>1e-8:
                        length=0.
                    length+=r['held_span_s']
                    highest=max(highest,length)
                    last=r['delivery_time_s']+r['held_span_s']
                else:
                    last=None
                    length=0.
            positive=[r for r in rows if r['physical_contact_at_exposure']]
            gates.append(dict(**key,gate=gate.upper(),exposures=len(rows),good=census['GOOD'],bad=census['BAD'],
                absent=census['NO_CANDIDATE'],unscored=census['UNSCORED'],accepted=states['VALID'],
                rejected=states['REJECTED'],unknown=states['UNKNOWN'],uncertain=states['UNCERTAIN'],
                good_accepted=mixed['GOOD','VALID'],bad_accepted=mixed['BAD','VALID'],
                accepted_error_fraction=ratio(mixed['BAD','VALID'],states['VALID']),good_retention=ratio(mixed['GOOD','VALID'],census['GOOD']),
                bad_accept_fraction=ratio(mixed['BAD','VALID'],census['BAD']),
                good_withheld=census['GOOD']-mixed['GOOD','VALID'],
                longest_bad_accepted_s=round(highest,12),contact_exposures=len(positive),
                contact_candidate_accepted=sum(r['candidate_present'] and r[g]=='VALID' for r in positive),
                contact_qualified_accepted=sum(r['candidate_status']=='GOOD' and r[g]=='VALID' for r in positive)))
        if sequence=='CONTACT':
            for name,(lo,hi) in WINDOWS.items():
                chosen=[r for r in rows if lo<=r['frame_id']<=hi]
                for group in SOURCE_LABELS:
                    prefix=group.lower()
                    number=sum(r[prefix+'_total_px'] for r in chosen)
                    recovered=sum(r[prefix+'_recovered_px'] or 0 for r in chosen)
                    coverage.append(dict(**key,window=name,source=group,exposure_count=len(chosen),opportunity_px=number,
                        recovered_px=recovered,recovered_fraction=ratio(recovered,number)))
    return gates,trans,coverage


def coobservation(root,groups,archive):
    freeze=json_obj(root/'configs/evaluation_protocol.json')
    verified={r['path']:archive.path(r['version'],r['path'],r['sha256']) for r in freeze['measurement_references']}
    d=list(jsonl(verified['raw/contact_attempt_001/decisions/coobservation_candidate.jsonl']))
    delivered=list(jsonl(verified['raw/contact_attempt_001/tactile/abstract_deliveries.jsonl']))
    samples={r['sample_id']:r for r in delivered}
    require(len(samples)==6747==len(delivered),'Original tactile delivery roster changed')
    require(json_obj(verified['configs/contact_policy.json'])['vision_diagnostic_max_age_s']==.20 and
            json_obj(verified['configs/tactile_contact_protocol.json'])['expiry_s']==.04,'Frozen diagnostic timing changed')
    decisions=[]
    for i,r in enumerate(d):
        require(i==r['decision_index'],'Missing original decision boundary')
        received=valid_tactile(r['sensed_tactile'],samples,r['source_step'],r['simulation_time_s'],.04)
        if received is not None:
            t=r['simulation_time_s']
            next_t=d[i+1]['simulation_time_s'] if i+1<len(d) else t
            decisions.append((i,r['source_step'],t,next_t,received))
    summaries,pairs,contact_rows=[],[],[]
    for (seq,branch,method,arm),entries in groups.items():
        if seq!='CONTACT':
            continue
        held=defaultdict(list)
        tactile=defaultdict(dict)
        delivery_steps=[r['delivery_step'] for r in entries]
        for i,step,t,next_t,sample in decisions:
            index=bisect_right(delivery_steps,step)-1
            if index<0:
                continue
            r=entries[index]
            fid=r['frame_id']
            if not (r['source_time_s']<=r['delivery_time_s']<=t and 0<=t-r['source_time_s']<=.20+1e-12):
                continue
            tactile[fid][sample['sample_id']]=sample
            end=max(t,min(next_t,r['source_time_s']+.20,sample['source_time_s']+.04))
            for gate in GATES:
                valid=(r['candidate_present'] and r[gate+'_state']=='VALID' and r[gate+'_available'] and
                       r[gate+'_is_new_observation'] and r['evidence_source_step']==r['source_step'] and
                       r['evidence_delivery_step']==r['delivery_step'])
                if not valid:
                    continue
                qualified=r['candidate_status']=='GOOD' and r['physical_contact_at_exposure']
                held[gate].append((t,end,fid,sample['sample_id'],qualified))
                pairs.append(dict(method=method,arm=arm,gate=gate.upper(),decision_index=i,decision_step=step,
                    start_sim_s=t,end_sim_s=end,frame_id=fid,frame_uid=r['frame_uid'],
                    frame_source_step=r['source_step'],frame_delivery_step=r['delivery_step'],
                    abstract_sample_id=sample['sample_id'],abstract_source_step=sample['source_step'],abstract_delivery_step=sample['delivery_step'],
                    left=sample['left'],right=sample['right'],qualified_contact=qualified))
        contact=[r for r in entries if r['physical_contact_at_exposure']]
        require([r['frame_id'] for r in contact]==list(range(1000,1013)),'Contact frame roster differs')
        ids={}
        for gate in GATES:
            eligible=[(a,b,f,s) for a,b,f,s,q in held[gate] if q]
            union=[]
            for a,b,_,_ in eligible:
                if union and a<=union[-1][1]+1e-8:
                    union[-1][1]=max(union[-1][1],b)
                else:
                    union.append([a,b])
            frames=sorted({f for _,_,f,_ in eligible})
            ids[gate]=set(frames)
            sumrow=dict(method=method,arm=arm,gate=gate.upper(),contact_exposures=len(contact),
                contact_candidate_count=sum(r['candidate_present'] for r in contact),
                contact_candidates_gate_accepted=sum(r['candidate_present'] and r[gate+'_state']=='VALID' for r in contact),
                contact_iou_qualified=sum(r['candidate_status']=='GOOD' for r in contact),
                contact_good_gate_valid=sum(r['candidate_status']=='GOOD' and r[gate+'_state']=='VALID' for r in contact),
                qualified_visual_tactile_exposure_count=len(frames),qualified_frames=frames,
                qualified_tactile_sample_count=len({s for _,_,_,s in eligible}),
                any_overlap_candidates=len({r[2] for r in held[gate]}),
                any_overlap_duration_s=round(sum(b-a for a,b,_,_,_ in held[gate]),12),
                first_last_exposure_span_s=round(entries[frames[-1]]['source_time_s']-entries[frames[0]]['source_time_s'],12) if frames else None,
                qualified_total_s=round(sum(b-a for a,b in union),12),
                longest_qualified_contiguous_s=round(max((b-a for a,b in union),default=0.),12),
                clock_scope='archived observation delivery and simulation decision grid; offline completed times remain distinct')
            if arm=='M0':
                require(sumrow['contact_candidates_gate_accepted']==13 and not frames and abs(sumrow['any_overlap_duration_s']-.862)<1e-7,
                        'Original baseline contact overlap did not reconcile')
            summaries.append(sumrow)
        for r in contact:
            used=sorted(tactile[r['frame_id']].values(),key=lambda t:t['source_step'])
            first=used[0] if used else {}
            contact_rows.append(dict(**r,tactile_sample_count=len(used),
                nonzero_tactile_sample_ids=json.dumps([s['sample_id'] for s in used],separators=(',',':')),
                first_tactile_sample_id=first.get('sample_id'),
                first_tactile_source_step=first.get('source_step'),first_tactile_delivery_step=first.get('delivery_step'),
                first_tactile_source_time_s=first.get('source_time_s'),first_tactile_delivery_time_s=first.get('delivery_time_s'),
                first_tactile_left=first.get('left'),first_tactile_right=first.get('right'),
                q1_qualified_coobs=r['frame_id'] in ids['q1'],q2_qualified_coobs=r['frame_id'] in ids['q2']))
    return contact_rows,summaries,pairs


def evaluate(root):
    spec=json_obj(root/'configs/recovery_evaluation_protocol.json')
    require(spec['status']=='FROZEN_BEFORE_REGION_RECOVERY_SCORING' and spec['iou_min']==.50,'Evaluation drift')
    base=json_obj(root/'results/baseline_reproduction.json')
    prefix=json_obj(root/'results/recovery_prefix_check.json')
    require(base['status']==prefix['status']=='PASS' and prefix['compared_rows']==2014,'Causal baseline and prefix required')
    branches,refs=freeze_runs(root)
    archive=SealedParents(root.parent)
    source=source_index(root)
    input_manifest=json_obj(root/'audit/immutable_recovery_sources.json')
    table_path='results/causal_replay_per_frame.csv'
    old=keyed(list(csv_rows(archive.path(input_manifest['baseline_version'],table_path,input_manifest['baseline_result_hashes'][table_path]))),
              ('sequence','branch','method','frame_id'))
    groups=score_all(root,branches,archive,old,source)
    payload=[r for v in groups.values() for r in v]
    require(len(payload)==22160,'Missing frame-arm score positions')
    gate,trans,coverage=metric_tables(groups)
    contact,summaries,pairs=coobservation(root,groups,archive)
    require(len(contact)==130 and len(summaries)==20,'Contact score roster incomplete')
    outputs={'recovery_per_frame.csv':payload,'contact_13_frames_comparison.csv':contact,
             'gate_metrics_by_sequence.csv':gate,'good964_bad49_transition.csv':trans,
             'source_recovery_contributions.csv':coverage,'coobs_archived_decision_intervals.csv':pairs}
    for name,values in outputs.items():
        if values:
            table(root/'results'/name,values)
    write_json(root/'results/coobservation_summary.json',summaries)
    write_json(root/'results/recovery_scoring_receipt.json',dict(status='PASS',prediction_rows=4432,
        arm_score_rows=len(payload),contact_arm_rows=len(contact),gate_rows=len(gate),archived_branches=len(branches),
        archived_rollouts=len({r['rollout_id'] for r in payload}),
        archived_physical_source_groups=len({r['physical_source_group_id'] for r in payload}),
        independent_new_source_groups=0,prefix_receipt_sha256=digest(root/'results/recovery_prefix_check.json'),
        replay_receipts=refs,provenance_table_sha256=digest(root/'results/region_source_by_frame.csv'),
        scoring_protocol_sha256=digest(root/'configs/recovery_evaluation_protocol.json'),
        output_sha256={name:digest(root/'results'/name) for name,values in outputs.items() if values},
        supervised_spatial_error_masks='packed bits, row-major, np.packbits big bit-order; valid-candidate FP and FN maps only',
        new_physics=0,new_yolo=0,new_renders=0))
    print('PASS',len(payload),'score rows;',len(contact),'contact-arm rows;',len(gate),'gate summary rows')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    evaluate(p.parse_args().root.resolve(strict=True))
