"""Recount scientifically decisive result tables using only the Python standard library."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path


POLICIES = {
    'baseline_Q1': ('old','old_q1_state'), 'baseline_Q2': ('old','old_q2_state'),
    'causal_Q1': ('new','new_q1_state'), 'causal_Q2': ('new','new_q2_state'),
}


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as f:
        for data in iter(lambda:f.read(1048576),b''):
            digest.update(data)
    return digest.hexdigest()


def rows(root,name):
    with (root/name).open(encoding='utf-8-sig',newline='') as f:
        yield from csv.DictReader(f)


def read(root,name):
    return json.loads((root/name).read_bytes())


def key(row):
    return row['sequence'],row['branch'],row['method']


def label(row, origin):
    if row[origin+'_candidate_present']=='False':
        assert row[origin+'_iou']==''
        return 'NO_CANDIDATE'
    iou=row[origin+'_iou']
    if not iou:
        return 'UNSCORED'
    numeric=float(iou)
    tp,fp,fn=(int(float(row[f'{origin}_{k}_px'])) for k in ('tp','fp','fn'))
    assert abs(numeric-tp/(tp+fp+fn))<=1e-12 and min(tp,fp,fn)>=0
    return 'GOOD' if numeric>=.50 else 'BAD'


def verify(root,mode):
    base=read(root,'results/baseline_reproduction.json')
    assert base['status']=='PASS' and base['exact_numeric_diagnostic_rows']==2026 and base['exact_mask_hash_rows']==2026
    prefix=read(root,'results/causal_candidate_prefix_check.json')
    assert prefix['status']=='PASS' and prefix['compared_rows']==2014
    protocol=read(root,'configs/motion_evaluation_protocol.json')
    assert protocol['iou_min']==.50
    freeze=read(root,'configs/motion_runtime_freeze.json')
    expected=read(root,'results/scoring_receipt.json')
    score_paths=('causal_replay_per_frame.csv','contact_13_frames_comparison.csv','good964_bad49_transition.csv',
                 'gate_metrics_by_sequence.csv','coobs_archived_decision_intervals.csv','focus_window_diagnostics.csv')
    for name in score_paths:
        if mode=='full' or (root/'results'/name).is_file():
            assert sha(root/'results'/name)==expected['output_sha256'][name]
    for path,h in freeze['source_files'].items():
        if mode=='full' or (root/path).is_file():
            assert sha(root/path)==h,path
    for required in ('source/mask_propagation.py','source/replay_motion.py','source/motion_context_veto.py','source/region_support_q2.py',
                     'source_snapshot/frozen_visual/tracking_algorithms.py','source_snapshot/frozen_visual/quality_gate.py',
                     'source_snapshot/frozen_visual/observation_pilot_vision.py'):
        assert (root/required).is_file(),required
    overall=Counter()
    decisions=defaultdict(Counter)
    changes=defaultdict(Counter)
    groups=set()
    rollouts=set()
    unique=set()
    primary={}
    for r in rows(root,'results/causal_replay_per_frame.csv'):
        k=key(r)
        frame=int(r['frame_id'])
        assert (*k,frame) not in unique
        unique.add((*k,frame))
        assert float(r['source_time_s'])<=float(r['delivery_time_s'])
        groups.add(r['physical_source_group_id'])
        rollouts.add(r['rollout_id'])
        labels={o:label(r,o) for o in ('old','new')}
        for o,v in labels.items():
            assert r[o+'_label']==v
        changes[k][labels['old'],labels['new']]+=1
        overall[k]+=1
        for p,(o,column) in POLICIES.items():
            decisions[k,p][labels[o],r[column]]+=1
        if k[0]=='CONTACT':
            primary[k[2],frame]=r
    assert len(unique)==expected['exposure_method_rows']==4432 and len(overall)==18
    assert len(groups)==expected['archived_physical_source_ids']==3
    assert len(rollouts)==expected['archived_rollouts']==6
    transition_count=0
    transition_seen=set()
    for r in rows(root,'results/good964_bad49_transition.csv'):
        tag=(r['old_label'],r['new_label'])
        token=(key(r),tag)
        assert token not in transition_seen
        transition_seen.add(token)
        val=changes[key(r)][tag]
        assert int(r['exposures'])==val
        transition_count+=val
    assert transition_count==len(unique)
    gate_rows=0
    gate_seen=set()
    for r in rows(root,'results/gate_metrics_by_sequence.csv'):
        token=(key(r),r['policy'])
        assert token not in gate_seen
        gate_seen.add(token)
        tally=decisions[token]
        for a,b,s in [('good_accept','GOOD','VALID'),('bad_accept','BAD','VALID'),
                      ('good_hard_rejected','GOOD','REJECTED')]:
            assert int(r[a])==tally[b,s],token
        for name,state in [('rejected','REJECTED'),('unknown','UNKNOWN'),('uncertain','UNCERTAIN'),('valid','VALID')]:
            assert int(r[name])==sum(n for (_,x),n in tally.items() if x==state),token
        gate_rows+=1
    assert gate_rows==72
    co=read(root,'results/coobservation_summary.json')
    by_policy={(r['method'],r['policy']):r for r in co}
    exposure_rows=0
    for r in rows(root,'results/contact_13_frames_comparison.csv'):
        method,fid=r['method'],int(r['frame_id'])
        assert 1000<=fid<=1012 and r['physical_contact_at_exposure']=='True'
        source=primary[method,fid]
        for col in ('frame_uid','old_iou','new_iou','fixed_iou','old_q1_state','new_q1_state','new_q2_state'):
            assert r[col]==source[col]
        for p in POLICIES:
            assert (r[p+'_qualified_coobs']=='True') == (fid in by_policy[method,p]['qualified_frames'])
        exposure_rows+=1
    assert exposure_rows==26 and len(by_policy)==8
    attached=json.loads((root/'results/fixed_pool_motion_summary.json').read_bytes())
    assert attached['status']=='PASS'
    for method in ('V1','V2'):
        assert sum(r['old_label']=='GOOD' for (m,_),r in primary.items() if m==method)==964
        assert sum(r['old_label']=='BAD' for (m,_),r in primary.items() if m==method)==49
    if (root/'results/coobs_archived_decision_intervals.csv').is_file():
        joined=defaultdict(list)
        for r in rows(root,'results/coobs_archived_decision_intervals.csv'):
            assert int(r['abstract_source_step'])<=int(r['abstract_delivery_step'])<=int(r['decision_step'])
            assert int(r['frame_source_step'])<=int(r['frame_delivery_step'])<=int(r['decision_step'])
            assert float(r['start_sim_s'])<=float(r['end_sim_s'])
            if r['contact_sampled_qualified']=='True':
                joined[r['method'],r['policy']].append(r)
        for k,result in by_policy.items():
            accepted=joined[k]
            assert sorted({int(r['frame_id']) for r in accepted})==result['qualified_frames']
            assert len({r['abstract_sample_id'] for r in accepted})==result['qualified_tactile_sample_count']
            assert abs(sum(float(r['end_sim_s'])-float(r['start_sim_s']) for r in accepted) -
                       result['qualified_total_s'])<1e-8
    verdict=read(root,'results/acceptance.json')
    for method in ('V1','V2'):
        selected=[r for r in rows(root,'results/independent_causal_motion_error.csv')
                  if r['method']==method and 1000<=int(r['frame_id'])<=1012 and r['status']=='compared']
        cnt=sum(int(r['n_common_model_points']) for r in selected)
        rec=verdict['independent_motion_metrics'][method+':contact13']
        assert rec['causal_comparison_points']==cnt
        if cnt:
            val=sum(int(r['n_common_model_points'])*float(r['causal_mean_px']) for r in selected)/cnt
            assert abs(val-rec['causal_mean_px_veto'])<1e-12
    assert verdict['formal_M0_M6']=='HOLD' and all(count==0 for count in verdict['new_activity'].values())
    if mode=='full':
        index=read(root,'experiment_manifest.json')
        for r in index['artifacts']:
            assert sha(root/r['path'])==r['sha256'],r['path']
        art=read(root,'figures/figure_manifest.json')
        assert art['figure_count']==4
        for item in art['figures']:
            for ref in item['artifacts']:
                assert sha(root/'figures'/ref['path'])==ref['sha256']
        assert sha(root/'results/fixed_pool_motion_comparison.csv')==expected['fixed_comparison_sha256']
    if mode=='chat':
        for r in rows(root,'来源对应表.csv'):
            assert sha(root/r['local_path'])==r['full_content_sha256'],r['local_path']
    return dict(status='READBACK_PASS',mode=mode,exposure_method_rows=len(unique),contact_method_rows=exposure_rows,
                gate_summary_rows=gate_rows,physical_source_group_ids=len(groups),archived_rollouts=len(rollouts),
                coobservation_summary_rows=len(co),candidate_IoU_rebuilt_from_sealed_pixel_counts=True,
                scientific_scope='offline score, state and provenance tables; regenerating rasters requires parent RGB-D')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--mode',choices=('full','chat'),required=True)
    args=p.parse_args()
    print(json.dumps(verify(args.root.resolve(strict=True),args.mode),ensure_ascii=False,indent=2))
