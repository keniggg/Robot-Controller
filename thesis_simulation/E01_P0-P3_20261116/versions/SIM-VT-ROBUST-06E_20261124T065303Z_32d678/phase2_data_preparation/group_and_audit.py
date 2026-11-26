"""Validate provenance, foreign keys and paired clocks. No split allocation or fitting."""
import csv, gzip, hashlib, json
from collections import Counter,defaultdict
from pathlib import Path
D=Path(__file__).resolve().parent
def read(name):
    return json.loads((D/name).read_text())
def write(name,obj):
    (D/name).write_text(json.dumps(obj,indent=2,ensure_ascii=False)+'\n')
def rows(name):
    with gzip.open(D/name,'rt') as f:yield from csv.DictReader(f)
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
registry=read('group_registry.json'); report=read('coverage.json'); assets=[]
for r in registry:
    p=D.parent.parent/r['version']; src='raw/contact_attempt_001/observation_result.json'
    path=p/src; dig=sha(path); manifest=(p/'SHA256SUMS').read_text().splitlines();assert f'{dig}  {src}' in manifest
    a=json.loads(path.read_text())
    for k in ['physical_source_group_id','initialization_group_id','object_instance_id','parent_snapshot_id']:
        assert a[k] and (r.get(k) is None or a[k]==r[k]);r[k]=a[k]
    r['rollout_id']=a.get('rollout_id') or r['run_id']
    r['origin_id_source']=src;r['receipt_sha256']=dig
    assets.append({'version':p.name,'file':src,'sha256':dig})
links=defaultdict(set)
for r in registry:
    for k in ['physical_source_group_id','initialization_group_id','parent_snapshot_id']:
        links[(k,r[k])].add(r['run_id'])
blocks=[]
for r in registry:
    group={r['run_id']}
    while True:
        old=set(group)
        for domain in links.values():
            if group&domain:group|=domain
        if old==group:break
    block=sorted(group)
    if block not in blocks:blocks.append(block)
    r['leakage_block_id']=hashlib.sha256('\n'.join(block).encode()).hexdigest()[:16]
write('grouped_rollouts.json',{'assignments':registry,'connected_components':blocks,'development_only':True,'unseen_test_groups':0})
seen_dec=set();labels=set(); tactile={}; missing=defaultdict(Counter); denom=Counter(); columns={}
for p in sorted(D.rglob('*.csv.gz')):
    rel=str(p.relative_to(D))
    for x in rows(rel):
        denom[rel]+=1
        if rel not in columns:columns[rel]=list(x)
        for k,v in x.items():
            if not v:missing[rel][k]+=1
        if p.name=='contact_by_step.csv.gz':
            labels.add((x['run_id'],int(x['source_step'])))
        elif p.name=='tactile.csv.gz' and x['delivered_sample_id']:
            t=x['delivered_sample_id'];assert t not in tactile;tactile[t]=int(x['receive_ns'])
assert not any({'contact_label','visible_mask_rel','m3_iou','actual_robot_target_contact'}&set(h) for k,h in columns.items() if k.startswith('observations/'))
last={}; num=Counter()
for a in rows('observations/decisions.csv.gz'):
    k=(a['run_id'],int(a['source_step']));assert k not in seen_dec and k in labels;seen_dec.add(k)
    tm=(float(a['sim_s']),int(a['wall_ns'])); prev=last.get(k[0]);assert prev is None or (tm[0]>prev[0] and tm[1]>=prev[1]);last[k[0]]=tm
    if a['tactile_sample_id']:
        assert tactile[a['tactile_sample_id']]<=int(a['tactile_use_ns'])<=tm[1]
        num['tactile_causal_use_verified']+=1
assert len(labels)==len(seen_dec)
for a in rows('observations/decision_visual_refs.csv.gz'):
    if a['frame_uid']:
        num['matched_visual_refs']+=1
        assert a['sim_causal']=='True'
        if a['wall_receipt_causal']:
            assert a['wall_receipt_causal']=='True';num['wall_verified_visual_refs']+=1
        else:num['wall_unverified_visual_refs']+=1
audit={'units':'row counts; same exposure represented once in exposures, then once per method in scores and visual quality; same frame can be reused by successive decisions','rows':dict(denom),'missing_by_field':dict(missing),'field_names':columns,'actual_causal_checks':dict(num),'joined_contact_truth_steps':len(seen_dec),'partitions':{'seen_rollouts':len(registry),'group_blocks':len(blocks),'objects':len({r['object_instance_id']for r in registry}),'blind_holdouts':0},'labels_present':dict(sum([Counter(x['label_counts']) for x in report['runs']],Counter())),'blocking':['no unseen holdout','one carton instance','no active left-only or bilateral label in these four rollouts','no C0-C4 assigned interventions','CONTACT-COOBS has no verified post-gate receipt and no Q2/M3','trajectory public feedback samples known but transport receipt not recorded']}
write('missing_and_join_audit.json',audit)
proto=next(D.parent.parent.glob('SIM-VT-ROBUST-06D_*/phase2_preparation/实验矩阵.json')); protocol=json.loads(proto.read_text())
assets.append({'version':proto.parents[1].name,'file':str(proto.relative_to(proto.parents[1])),'sha256':sha(proto)})
mods={'tactile':['observations/tactile.csv.gz:left,right,valid_left,valid_right','observations/decisions.csv.gz:tactile_sample_id,tactile_use_ns'],'vision':['observations/exposures.csv.gz:frame_uid,rgb_rel,depth_rel','observations/decision_visual_refs.csv.gz:frame_uid,available'],'quality':['observations/visual_quality.csv.gz:q1_state,q2_state','observations/decision_visual_refs.csv.gz:age_s,wall_receipt_causal'],'supervision':['independent_evaluation_only/contact_by_step.csv.gz:source_step,contact_label'],'feedback':['observations/robot_feedback.csv.gz:actual_q1_rad,actual_left_m,actual_right_m']}
mods['advice']=['observations/advisory_only.csv.gz:e04_requested,e04_proposed,e04_permitted,advisory_only']
mods['stop']=['observations/historical_stop_events.csv.gz:event,step,wall_ns']
def requirements(name):
    if name in ['M0','M1']:return ['tactile','supervision']
    if name=='M2':return ['vision','supervision']
    if name=='M3':return ['vision','tactile','supervision']
    if name.startswith('M'):return ['vision','tactile','quality','supervision']
    if name=='C0':return ['feedback','stop','supervision']
    if name=='C1':return ['feedback','tactile','advice','stop','supervision']
    return ['feedback','vision','tactile','quality','advice','stop','supervision']
controls=[]
for family in ['models','controls']:
    for name,definition in protocol[family].items():
        req=[f for m in requirements(name) for f in mods[m]]
        for item in req:
            rel,ff=item.split(':');assert all(c in columns[rel] for c in ff.split(','))
        controls.append({'name':name,'proposed_definition':definition,'observed_fields':req,'status':'HOLD','execution_count':0,'limitations':(['no unseen holdout','class left-only and bilateral absent','formal feature calibration and model freeze pending'] if family=='models' else ['no matched assigned controller rollout','no measured dynamic stop envelope for proposed path','synchronized effective command/feedback transport not verified'])})
write('method_field_audit.json',{'formal_definition':protocol['mapping_status'],'source_sha256':sha(proto),'field_checks':controls,'feature_namespace':'M3 region-estimation mask and proposed M3 multimodal estimator are different fields and codepaths'})
write('supplementary_source_files.json',assets)
print(json.dumps({'rows':dict(denom),'checks':dict(num),'classes':audit['labels_present'],'partitions':audit['partitions']}))
