"""Recount scientific subtables from the research or review ZIP using the standard library."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path


REVIEW_FIELDS=('sequence','branch','method','arm','frame_id','frame_uid','physical_source_group_id','rollout_id',
    'source_time_s','delivery_time_s','held_span_s','candidate_present','candidate_status','baseline_label',
    'tp_px','fp_px','fn_px','iou','pred_area_px','truth_area_px','addition_px','addition_tp_px','addition_fp_px',
    'r1_total_px','r1_recovered_px','r2_total_px','r2_recovered_px','r3_total_px','r3_recovered_px',
    'unknown_total_px','unknown_recovered_px','q1_state','q2_state','physical_contact_at_exposure')
WHOLE='results/recovery_per_frame.csv'
QUICK='results/review_per_frame.csv'
SCOPES={'whole':(0,1012),'original_bad49':(964,1012),'contact13':(1000,1012)}
SOURCES=('R1','R2','R3','UNKNOWN')
GATES=('Q1','Q2')


def get(root,key):
    return json.loads((root/key).read_bytes())


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for data in iter(lambda:f.read(1048576),b''):
            h.update(data)
    return h.hexdigest()


def csv_rows(root,key):
    with (root/key).open(encoding='utf-8-sig',newline='') as f:
        yield from csv.DictReader(f)


def small_table(root):
    with (root/QUICK).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,REVIEW_FIELDS)
        w.writeheader()
        for r in csv_rows(root,WHOLE):
            w.writerow({k:r[k] for k in REVIEW_FIELDS})
    meta=dict(status='DERIVED_COLUMN_PROJECTION',parent=WHOLE,parent_sha256=sha(root/WHOLE),
              review=QUICK,review_sha256=sha(root/QUICK),fields=REVIEW_FIELDS)
    with (root/'audit/review_table_lineage.json').open('x',encoding='utf-8') as f:
        json.dump(meta,f,ensure_ascii=False,indent=2)
        f.write('\n')


def discrete(row):
    if row['candidate_present']=='False':
        assert row['iou']=='' and row['tp_px']=='' and row['fp_px']==''
        return 'NO_CANDIDATE'
    if row['iou']=='':
        return 'UNSCORED'
    tp,fp,fn=tuple(int(row[k]) for k in ('tp_px','fp_px','fn_px'))
    assert min(tp,fp,fn)>=0
    assert tp+fp==int(row['pred_area_px']) and tp+fn==int(row['truth_area_px'])
    v=tp/(tp+fp+fn)
    assert abs(v-float(row['iou']))<=1e-12
    return 'GOOD' if v>=.50 else 'BAD'


def key(row):
    return row['sequence'],row['branch'],row['method'],row['arm']


def verify(root,mode):
    p0=get(root,'results/baseline_reproduction.json')
    prefix=get(root,'results/recovery_prefix_check.json')
    score=get(root,'results/recovery_scoring_receipt.json')
    assert p0['exposures']==1013 and p0['candidate_hashes_read_back']==2026 and p0['status']=='PASS'
    assert prefix['compared_rows']==2014 and prefix['status']=='PASS'
    assert score['status']=='PASS' and score['arm_score_rows']==22160 and score['new_physics']==score['new_yolo']==0
    assert get(root,'configs/recovery_evaluation_protocol.json')['iou_min']==.50
    assert get(root,'results/acceptance.json')['formal_M0_M6']=='HOLD'
    for rel in ('source/region_recovery.py','source/replay_region_recovery.py','source/region_support_q2.py',
                'source_snapshot/frozen_visual/tracking_algorithms.py','source_snapshot/frozen_visual/quality_gate.py',
                'source_snapshot/frozen_visual/observation_pilot_vision.py'):
        assert (root/rel).is_file(),rel
    for name,h in score['output_sha256'].items():
        asset=root/'results'/name
        if mode=='full' or asset.is_file():
            assert sha(asset)==h,name
    slim=get(root,'audit/review_table_lineage.json')
    assert slim['fields']==list(REVIEW_FIELDS) and sha(root/slim['review'])==slim['review_sha256']
    if mode=='full':
        from itertools import zip_longest
        assert sha(root/slim['parent'])==slim['parent_sha256']
        for a,b in zip_longest(csv_rows(root,WHOLE),csv_rows(root,QUICK)):
            assert a is not None and b=={c:a[c] for c in REVIEW_FIELDS}
    ids=set()
    tally=Counter()
    census=defaultdict(Counter)
    quality=defaultdict(Counter)
    transitions=defaultdict(Counter)
    sources=defaultdict(lambda:[0,0])
    main={}
    physical=set()
    rollouts=set()
    for row in csv_rows(root,WHOLE if mode=='full' else QUICK):
        k=key(row)
        frame=int(row['frame_id'])
        assert (*k,frame) not in ids and float(row['source_time_s'])<=float(row['delivery_time_s'])
        ids.add((*k,frame))
        physical.add(row['physical_source_group_id'])
        rollouts.add(row['rollout_id'])
        result=discrete(row)
        assert result==row['candidate_status']
        if row['candidate_present']=='True':
            assert int(row['addition_px'])==int(row['addition_tp_px'])+int(row['addition_fp_px'])
        census[k][result]+=1
        transitions[k][row['baseline_label'],result]+=1
        for gate in GATES:
            quality[k,gate][result,row[gate.lower()+'_state']]+=1
        if k[0]=='CONTACT':
            main[k[2],k[3],frame]=row
            if row['candidate_present']=='True':
                assert sum(int(row[a.lower()+'_recovered_px']) for a in SOURCES)==int(row['addition_tp_px'])
            for scope,(lo,hi) in SCOPES.items():
                if lo<=frame<=hi:
                    for cls in SOURCES:
                        total,recovered=(int(row[f'{cls.lower()}_{suffix}_px'] or 0) for suffix in ('total','recovered'))
                        assert 0<=recovered<=total
                        dest=sources[k,scope,cls]
                        dest[0]+=total
                        dest[1]+=recovered
    assert len(ids)==22160 and len(census)==90 and len(physical)==3 and len(rollouts)==6
    assert census['CONTACT','nominal','V1','M0']==census['CONTACT','nominal','V2','M0']=={'GOOD':964,'BAD':49}
    for r in csv_rows(root,'results/good964_bad49_transition.csv'):
        n=transitions[key(r)][r['baseline_label'],r['candidate_status']]
        assert n==int(r['exposures'])
        tally['transitions']+=n
    assert tally['transitions']==len(ids)
    for r in csv_rows(root,'results/gate_metrics_by_sequence.csv'):
        k=key(r)
        q=quality[k,r['gate']]
        assert int(r['good'])==census[k]['GOOD'] and int(r['bad'])==census[k]['BAD']
        assert int(r['good_accepted'])==q['GOOD','VALID'] and int(r['bad_accepted'])==q['BAD','VALID']
        for a,b in [('accepted','VALID'),('rejected','REJECTED'),('unknown','UNKNOWN'),('uncertain','UNCERTAIN')]:
            assert int(r[a])==sum(n for (_,state),n in q.items() if state==b)
        tally['gate_rows']+=1
    assert tally['gate_rows']==180
    for r in csv_rows(root,'results/source_recovery_contributions.csv'):
        want=sources[key(r),r['window'],r['source']]
        assert [int(r['opportunity_px']),int(r['recovered_px'])]==want
        assert (r['recovered_fraction']=='')==(want[0]==0)
        tally['provenance_rows']+=1
    assert tally['provenance_rows']==120
    by_co={(r['method'],r['arm'],r['gate']):r for r in get(root,'results/coobservation_summary.json')}
    for r in csv_rows(root,'results/contact_13_frames_comparison.csv'):
        f=int(r['frame_id'])
        assert 1000<=f<=1012
        pi=(r['method'],r['arm'])
        a=main[pi+(f,)]
        for q in ('frame_uid','iou','q1_state','q2_state','fp_px','fn_px'):
            assert a[q]==r[q]
        for gate in GATES:
            assert (r[gate.lower()+'_qualified_coobs']=='True')==(f in by_co[pi+(gate,)]['qualified_frames'])
        tally['contact_rows']+=1
    assert tally['contact_rows']==130
    count_co=defaultdict(set)
    dur=defaultdict(float)
    for r in csv_rows(root,'results/coobs_archived_decision_intervals.csv'):
        a,b,c=tuple(int(r[k]) for k in ('frame_source_step','frame_delivery_step','decision_step'))
        assert a<=b<=c and int(r['abstract_source_step'])<=int(r['abstract_delivery_step'])<=c
        if r['qualified_contact']=='True':
            k=(r['method'],r['arm'],r['gate'])
            count_co[k].add(int(r['frame_id']))
            dur[k]+=float(r['end_sim_s'])-float(r['start_sim_s'])
    assert len(by_co)==20
    for k,r in by_co.items():
        assert sorted(count_co[k])==r['qualified_frames']
        assert abs(dur[k]-r['qualified_total_s'])<1e-8
    if mode=='full':
        for record in get(root,'experiment_manifest.json')['artifacts']:
            assert sha(root/record['path'])==record['sha256']
        figs=get(root,'figures/figure_manifest.json')
        assert figs['figure_count']==5
        rebuilt=get(root,'audit/figure_rebuild.json')
        assert rebuilt['status']=='PASS' and rebuilt['matching_files']==16
        for name,h in rebuilt['files'].items():
            assert sha(root/'figures'/name)==h,name
    if mode=='chat':
        for r in csv_rows(root,'来源对应表.csv'):
            assert sha(root/r['local_path'])==r['full_content_sha256']
    return dict(status='READBACK_PASS',mode=mode,rows=len(ids),contact_arm_method_rows=tally['contact_rows'],
        gates=tally['gate_rows'],provenance_rows=tally['provenance_rows'],source_groups=len(physical),
        count_from_raster_derived_pixel_metrics_and_gate_states=True,
        complete_algorithm_replay_requires_frozen_parent_RGBD=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--mode',choices=('prepare_review','full','chat'),required=True)
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    if a.mode=='prepare_review':
        small_table(root)
    else:
        print(json.dumps(verify(root,a.mode),ensure_ascii=False,indent=2))
