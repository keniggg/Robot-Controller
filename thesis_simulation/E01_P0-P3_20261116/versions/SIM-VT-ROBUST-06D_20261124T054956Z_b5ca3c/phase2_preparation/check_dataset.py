"""Read-only phase-2 CSV indexing preflight. Never opens devices or imports model code."""
import argparse
import csv
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

def check(registry, decisions, labels, unseen_object=False):
    def require(ok, reason):
        if not ok:
            raise ValueError(reason)
    def time(row, field):
        t = int(row[field])
        require(t >= 0, field)
        return t
    split_for = {}
    streams = {}
    instances = defaultdict(set)
    for r in registry:
        run = r['rollout_id']
        split = r['split']
        require(run and run not in streams and split in ('train', 'val', 'test'), 'duplicate rollout or invalid split')
        streams[run] = split
        for col in ('physical_source_group_id','initialization_group_id','lineage_id'):
            ident = r[col]
            require(bool(ident) and split_for.setdefault((col, ident), split) == split, 'split leak or missing ' + col)
        require(r['object_instance_id'] and r['condition'], 'missing condition/instance')
        instances[r['object_instance_id']].add(split)
    require(set(streams.values()) == {'train','val','test'}, 'missing a split')
    if unseen_object:
        require(all(len(v)==1 for v in instances.values()), 'unseen-object split leak')
    forbidden = {'contact_ground_truth','contact_label','label_valid','visible_target_mask','target_true_pose','ground_truth_IoU','m0_iou','m3_iou'}
    allowed = {'rollout_id','decision_id','decision_sim_ns','decision_wall_ns','clock_id',
               'left_response','right_response','valid_left','valid_right'}
    for mod in ('visual','tactile'):
        allowed.update(mod+'_'+suffix for suffix in ('id','sample_sim_ns','delivery_sim_ns','sample_wall_ns','receive_wall_ns','use_wall_ns','clock_id','quality'))
    seen_ids, clocks, samples = set(), {}, {}
    quality = Counter()
    for r in decisions:
        require(not (set(r) & forbidden) and set(r)==allowed, 'decision index violates field whitelist')
        run, ident = r['rollout_id'], r['decision_id']
        key = (run, ident)
        require(run in streams and ident and key not in seen_ids, 'unknown or duplicate decision')
        seen_ids.add(key)
        sim,wall = time(r,'decision_sim_ns'),time(r,'decision_wall_ns')
        clock=r['clock_id']
        require(bool(clock), 'missing decision clock')
        if run in clocks:
            s0,w0,c0=clocks[run]
            require(clock==c0 and sim>s0 and wall>=w0, 'decision clock discontinuity')
        clocks[run]=(sim,wall,clock)
        for mod in ('visual','tactile'):
            prefix=mod+'_'
            q=r[prefix+'quality']
            require(q in ('VALID','UNKNOWN','REJECTED','EXPIRED'), 'invalid quality')
            quality[mod+'_'+q]+=1
            uid=r[prefix+'id']
            if not uid:
                require(q=='UNKNOWN' and all(not r[prefix+name] for name in ('clock_id','sample_sim_ns','delivery_sim_ns','sample_wall_ns','receive_wall_ns','use_wall_ns')), 'sample absent but clock or quality supplied')
                continue
            require(r[prefix+'clock_id']==clock,'clock domains unresolved')
            s,d,ws,wr,wu=(time(r,prefix+k) for k in ('sample_sim_ns','delivery_sim_ns','sample_wall_ns','receive_wall_ns','use_wall_ns'))
            require(s<=d<=sim and ws<=wr<=wu<=wall, 'future observation/receipt')
            src=(run,mod,uid)
            require(samples.setdefault(src,(s,d,ws,wr))==(s,d,ws,wr), 'sample identity remapped')
        for side in ('left','right'):
            flag=r['valid_'+side];value=r[side+'_response']
            require(flag in ('0','1'),'invalid side-valid flag')
            if flag=='1':
                require(r['tactile_id'] and math.isfinite(float(value)), 'missing or nonfinite valid tactile response')
            elif value:
                require(r['tactile_id'] and math.isfinite(float(value)), 'orphaned tactile value')
        if r['tactile_quality']=='VALID':
            require(r['valid_left']=='1' and r['valid_right']=='1','invalid channel used as complete tactile')
    require(set(clocks)==set(streams), 'rollout lacks decision sequence')
    truth={}
    for r in labels:
        k=(r['rollout_id'],r['decision_id'])
        valid=r['label_valid'];label=r['contact_label']
        require(k in seen_ids and k not in truth, 'invalid label join')
        require((valid=='1' and label in ('none','left_only','right_only','bilateral')) or
                (valid=='0' and label=='UNKNOWN'), 'invalid contact label')
        truth[k]=label
    require(set(truth)==seen_ids, 'unlabelled decision; register UNKNOWN explicitly')
    return dict(index_status='PASS',formal_admission='HOLD',rollouts=len(streams),physical_source_groups=len({r['physical_source_group_id'] for r in registry}),decisions=len(seen_ids),distinct_sample_ids=len(samples),counts=dict(quality),labels=dict(Counter(truth.values())))

def self_test():
    registry=[]; decisions=[]; labels=[]
    for split in ('train','val','test'):
        registry.append(dict(rollout_id=split,split=split,lineage_id=split,physical_source_group_id=split,initialization_group_id=split,condition='synthetic_schema_only',object_instance_id=split))
        r=dict(rollout_id=split,decision_id='0',decision_sim_ns='21',decision_wall_ns='51',clock_id='mono',left_response='0',right_response='1',valid_left='1',valid_right='1')
        for m in ('visual','tactile'):
            for k,v in dict(id='s',quality='VALID',clock_id='mono',sample_sim_ns='10',delivery_sim_ns='20',sample_wall_ns='15',receive_wall_ns='31',use_wall_ns='44').items():
                r[m+'_'+k]=v
        decisions.append(r)
        labels.append(dict(rollout_id=split,decision_id='0',contact_label='right_only',label_valid='1'))
    check(registry,decisions,labels,True)
    cases=[(registry,1,'lineage_id','train'),(registry,2,'object_instance_id','train'),(decisions,1,'visual_delivery_sim_ns','22'),(decisions,0,'visual_clock_id','alien'),(decisions,0,'right_response','nan'),(labels,1,'contact_label','unknown-as-0')]
    for table,i,key,v in cases:
        old=table[i][key];table[i][key]=v
        try: check(registry,decisions,labels,True)
        except ValueError: pass
        else:raise RuntimeError('missed regression '+key)
        finally: table[i][key]=old
    print('PASS 1 valid fixture and 6 expected failures; training 0, hardware 0')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('registry','decisions','labels'):
        parser.add_argument('--'+name,type=Path)
    parser.add_argument('--self-test',action='store_true');parser.add_argument('--unseen-object',action='store_true');a=parser.parse_args()
    if a.self_test:self_test()
    else:
        tables=[]
        for path in (a.registry,a.decisions,a.labels):
            if path is None:parser.error('three CSV inputs required')
            with path.open(encoding='utf-8-sig',newline='') as f:tables.append(list(csv.DictReader(f)))
        try:print(json.dumps(check(*tables,unseen_object=a.unseen_object),ensure_ascii=False))
        except (ValueError,KeyError) as e:sys.exit('HOLD: '+str(e))
