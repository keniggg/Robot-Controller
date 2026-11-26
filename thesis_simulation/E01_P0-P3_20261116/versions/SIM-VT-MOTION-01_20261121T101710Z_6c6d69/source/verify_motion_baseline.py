"""Check that instrumented current cumulative replay reproduces the sealed base."""
import argparse
from collections import Counter
from pathlib import Path

from regression_inputs import digest, json_obj, jsonl, csv_rows, keyed, require
from score_mask_prop import write_json


REPLAY='predictions/motion_baseline/CONTACT__nominal'
ORIGIN='predictions/causal/CONTACT__nominal'
PARENT_TABLE='results/causal_replay_per_frame.csv'


def content(row,k):
    obj=row.get(k)
    return (obj.get('sha256'),obj.get('area_px')) if obj else None


def normalized(value):
    if isinstance(value,dict):
        return {k:normalized(v) for k,v in value.items()}
    if isinstance(value,list):
        return [normalized(v) for v in value]
    if isinstance(value,str) and value.startswith(REPLAY+'/'):
        return ORIGIN+value[len(REPLAY):]
    return value


def verify(root):
    source=json_obj(root/'audit/motion_parent_sources.json')
    parent=root.parent/source['mask_prop_version']
    a=json_obj(root/'results/motion_baseline_exact.json')
    require('PASS' in a['status'],'Instrumented baseline not exact')
    proof=json_obj(root/REPLAY/'causal_replay_receipt.json')
    require(proof['status']=='PASS' and proof['supervision_loaded'] is False,'Baseline receipt')
    local=root/REPLAY/'causal_rows.jsonl'
    require(digest(local)==proof['rows_sha256'],'Modified baseline row set')
    old=parent/ORIGIN/'causal_rows.jsonl'
    require(digest(old)==source['parent_result_bindings'][ORIGIN+'/causal_rows.jsonl'],'Parent method roster changed')
    prior=list(jsonl(old))
    replay=list(jsonl(local))
    require(len(prior)==len(replay)==2026,'Wrong baseline exposure roster')
    archive=parent/PARENT_TABLE
    require(digest(archive)==source['parent_result_bindings'][PARENT_TABLE],'Unbound archive scores')
    official=keyed([r for r in csv_rows(archive) if r['sequence']=='CONTACT'],('method','frame_id'))
    values={m:Counter() for m in ('V1','V2')}
    masks=0
    timing=['frame_uid','source_step','source_time_s','delivery_step','delivery_time_s',
        'evidence_frame_id','evidence_source_step','evidence_source_time_s','evidence_delivery_step','evidence_delivery_time_s',
        'last_detector_frame_id','last_detector_success_time_s','last_detector_delivery_time_s']
    exact_diagnostics=0
    for older,new in zip(prior,replay):
        m,f=new['method'],new['frame_id']
        require((older['method'],older['frame_id'])==(m,f),'Baseline identity')
        for k in timing:
            require(new.get(k)==older.get(k),'Baseline clock field '+k)
        for k in ('candidate_mask','reject_proposal','q1_visual','q2_visual'):
            require(content(new,k)==content(older,k),'Baseline mask mismatch '+k)
        for k in ('q1_state','q2_state','q1_reason','q2_reason','is_new_observation','tracker_valid','q1_is_new_observation','q2_is_new_observation'):
            require(new.get(k)==older.get(k),'Baseline discrete state '+k)
        for k in ('diagnostics','transform','q2_features'):
            require(normalized(new.get(k))==normalized(older.get(k)),'Baseline numeric diagnostics differ '+k)
        exact_diagnostics+=1
        score=official[m,str(f)]
        c=values[m]
        sha=new['candidate_mask']['sha256'] if new['candidate_mask'] else ''
        require(sha==score['new_mask_sha256'] and
                new['q1_state']==score['new_q1_state'] and new['q2_state']==score['new_q2_state'],
                'Archived score not paired to the same candidate')
        if sha:
            masks+=1
        q='good' if float(score['new_iou'])>=.5 else 'bad'
        c[q]+=1
        for gate in ('q1','q2'):
            c[q+'_accepted_'+gate]+=int(new[gate+'_state']=='VALID')
        if score['physical_contact_at_exposure']=='True':
            c['contact']+=1
            c['contact_good']+=q=='good'
            c['contact_candidates_accepted_q1']+=new['q1_state']=='VALID'
            c['contact_candidates_accepted_q2']+=new['q2_state']=='VALID'
    for m,c in values.items():
        require((c['good'],c['bad'],c['bad_accepted_q1'],c['bad_accepted_q2'],
                c['contact'],c['contact_good'],c['contact_candidates_accepted_q1'],c['contact_candidates_accepted_q2'])==
                (964,49,49,49,13,0,13,13),'Current MASK-PROP baseline failed for '+m)
    co=parent/'results/coobservation_summary.json'
    require(digest(co)==source['parent_result_bindings']['results/coobservation_summary.json'],'Unbound baseline coobs')
    require(all(r['qualified_visual_tactile_exposure_count']==0 and r['first_last_exposure_span_s'] is None and
                r['longest_qualified_contiguous_s']==0. for r in json_obj(co) if r['policy'].startswith('causal_')),
                'Historical cumulative baseline was not zero contact')
    result=dict(status='PASS',condition='current MASK-PROP accumulator, not the legacy recursive propagation',
        unique_exposures=1013,method_rows=2026,exact_mask_hash_rows=masks,exact_numeric_diagnostic_rows=exact_diagnostics,
        identical_discrete_and_archive_source_delivery_rows=2026,
        instrumented_check_receipt_sha256=digest(root/'results/motion_baseline_exact.json'),
        fresh_baseline_rows_sha256=digest(local),archived_baseline_rows_sha256=digest(old),counts={m:dict(c) for m,c in values.items()},
        contact_qualified_coobs=0,only_source_and_delivery_sim_clocks_compared=True,offline_wall_times_not_compared_as_online=True)
    write_json(root/'results/baseline_reproduction.json',result)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    r=verify(p.parse_args().root.resolve(strict=True))
    print(r['status'],r['counts'])
