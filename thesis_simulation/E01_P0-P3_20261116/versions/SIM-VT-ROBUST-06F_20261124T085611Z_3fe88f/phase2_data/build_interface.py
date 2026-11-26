"""Stream a causal exposure/decision interface, with held-out labels in separate files."""
import csv
import gzip
import io
import json
import shutil
import sys
from collections import Counter, defaultdict
from contextlib import ExitStack
from itertools import zip_longest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from common import *
BASE='phase2_data_preparation/'
OUT=ROOT/'phase2_data'
def main():
    bindings={}
    def frozen(rel):
        p=source('E',BASE+rel);bindings[rel]=digest(p);return p
    for sub in ('observations','independent_evaluation_only'):
        folder=OUT/sub;folder.mkdir()
        for s in sorted((PARENTS['E']/BASE/sub).glob('*.csv.gz')):
            p=frozen(sub+'/'+s.name);dest=folder/s.name
            with p.open('rb') as i,dest.open('xb') as o:shutil.copyfileobj(i,o,1024*1024)
            assert digest(dest)==bindings[sub+'/'+s.name]
    for name in ['grouped_rollouts.json','method_field_audit.json','missing_and_join_audit.json','source_files.json','supplementary_source_files.json']:
        p=frozen(name);(OUT/name).write_bytes(p.read_bytes())
    groups={i['run_id']:i for i in get(OUT/'grouped_rollouts.json')['assignments']}
    buckets=defaultdict(Counter)
    def read(sub,name):
        with gzip.open(OUT/sub/(name+'.csv.gz'),'rt',encoding='utf-8-sig',newline='') as src:
            yield from csv.DictReader(src)
    o='observations';s='independent_evaluation_only'
    exposure={r['frame_uid']:r for r in read(o,'exposures')}
    qual={(r['frame_uid'],r['method']):r for r in read(o,'visual_quality')}
    touch={r['delivered_sample_id']:r for r in read(o,'tactile') if r['delivered_sample_id']}
    stream=iter(read(o,'decision_visual_refs'))
    ids=['group_id','init_id','run_id','decision_id','source_step','decision_sim_s','decision_wall_ns','method','frame_uid',
        'exposure_step','exposure_sim_s','frame_delivery_step','frame_method_use_ns','frame_available','q1','q2','m3_mask_sha256','age_s',
        'wall_causal_verified','sample_id','tactile_sample_step','tactile_delivery_step','tactile_use_ns','tactile_usable','tactile_nonzero']
    fields=Counter();counts=Counter();seen=set()
    with ExitStack() as stack:
        path=OUT/'observations'/'causal_decision_index.csv.gz'
        dest=stack.enter_context(path.open('xb'))
        gz=stack.enter_context(gzip.GzipFile(filename='',fileobj=dest,mode='wb',mtime=0,compresslevel=4))
        writer=csv.DictWriter(stack.enter_context(io.TextIOWrapper(gz,encoding='utf-8',newline='')),fieldnames=ids)
        writer.writeheader()
        for d in read(o,'decisions'):
            run=d['run_id'];key=(run,d['decision_id'])
            if key in seen:raise ValueError('duplicate decision')
            seen.add(key); g=groups[run];tid=d['tactile_sample_id']
            if tid:
                t=touch[tid]
                assert t['run_id']==run and int(t['source_step'])<=int(t['delivery_step'])<=int(d['source_step'])
                assert int(t['receive_ns'])<=int(d['tactile_use_ns'])<=int(d['wall_ns'])
            vv=[next(stream),next(stream)]
            assert {v['method'] for v in vv}=={'V1','V2'}
            for v in vv:
                assert (v['run_id'],v['decision_id'])==key
                e=exposure[v['frame_uid']];q=qual[v['frame_uid'],v['method']]
                assert e['run_id']==run and int(e['source_step'])<=int(v['delivery_step'])<=int(d['source_step'])
                assert v['sim_causal']=='True'
                if v['wall_receipt_causal']=='True':
                    times=[int(v[k]) for k in ['processing_completed_ns','publish_ns','receive_ns','use_ns']]+[int(d['wall_ns'])]
                    assert times==sorted(times)
                item=dict(zip(ids,[g['physical_source_group_id'],g['initialization_group_id'],run,d['decision_id'],d['source_step'],
                    d['sim_s'],d['wall_ns'],v['method'],v['frame_uid'],e['source_step'],e['sim_s'],v['delivery_step'],
                    v['use_ns'],v['available'],v['q1'],v['q2'],q['m3_mask_sha256'],v['age_s'],v['wall_receipt_causal'],
                    tid,d['sample_step'],d['delivery_step'],d['tactile_use_ns'],d['usable_tactile'],d['valid_nonzero']]))
                writer.writerow(item)
                for k,val in item.items():
                    if val=='':fields[k]+=1
                b=buckets[(run,v['method'])];b['rows']+=1;b['available']+=v['available']=='True'
                b['have_q2']+=bool(v['q2']);b['q2_unknown']+=v['q2']=='UNKNOWN'
                b['m3_present']+=bool(q['m3_mask_sha256']);b['have_wall_comparison']+=v['wall_receipt_causal']=='True'
                counts['paired_references']+=1
    assert next(stream,None) is None
    counts['unique_decisions']=len(seen);counts['unique_exposures']=len(exposure);counts['tactile_samples']=len(touch)
    counts['physical_groups']=len({g['physical_source_group_id'] for g in groups.values()})
    counts['independent_blind_groups']=sum(g['partition']!='development_seen' for g in groups.values())
    labels=Counter(r['contact_label'] for r in read(s,'contact_by_step'))
    evalrows=sum(1 for _ in read(s,'visual_scores'))
    assert set(x for x in ids if 'iou' in x or 'label' in x)==set()
    table('phase2_data/coverage_by_run_method.csv',[dict(run=k[0],method=k[1],**v) for k,v in buckets.items()])
    put('phase2_data/interface.json',dict(counts=dict(counts),missing={k:fields[k] for k in ids},supervision_by_decision=dict(labels),
        separate_score_rows=evalrows,join_keys=['run_id+decision_id+method','run_id+source_step','frame_uid+method','sample_id'],
        group_split='all three physical groups previously seen; keep both methods/derivatives in same assignment',
        source_identity=bindings,derived_observations_sha256=digest(path),methods='M0-M6 and C0-C4 proposals: see method_field_audit.json; formal HOLD',
        clocks='compare monotonic nanoseconds within a rollout; no interpolation',new_exposures=0,new_trials=0))
    print(dict(counts),dict(labels))
if __name__=='__main__':main()
