"""Reconcile all paired read-only FCL outputs against the frozen sample plan."""
import csv,json,hashlib
from pathlib import Path
D=Path(__file__).resolve().parent
def j(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,v):
    with p.open('x',encoding='utf-8') as f:json.dump(v,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
plan=j(D/'sample_plan.json');requests=plan['queries']
fcl=D/'native_static_run';receipt=j(fcl/'isolation_result.json')
assert receipt['passed'] and receipt['source_changed']==[] and receipt['boundary_attempts']==[] and receipt['import_violations']==[]
with (fcl/'fcl_rows.csv').open() as f: rows=list(csv.DictReader(f))
assert len(rows)==len(requests)==780
pairs={}
for q,r in zip(requests,rows):
    k=(int(r['station']),r['error'])
    assert (q['station'],q['error'])==k and r['finger_state']==q['finger_state']
    assert q['q8']==[float(r['q'+str(i)]) for i in range(1,9)]
    group=pairs.setdefault(k,{})
    assert r['finger_state'] not in group
    group[r['finger_state']]=r
assert len(pairs)==390
relations=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
all_scores=[]
for (station,error),vals in pairs.items():
    src,nom=vals['source_offset'],vals['reference']
    dl=abs(float(src['q7'])-float(nom['q7']))*1e6
    dr=abs(float(src['q8'])-float(nom['q8']))*1e6
    assert all(src['q'+str(i)]==nom['q'+str(i)] for i in range(1,7))
    for relation in relations:
        change=(float(src[relation])-float(nom[relation]))*1e6
        bound=dl if relation.startswith('Link7') else dr if relation.startswith('Link8') else max(dl,dr)
        all_scores.append(dict(row=station,error=error,relation=relation,nominal_fingers_mm=float(nom[relation])*1000,
            source_fingers_mm=float(src[relation])*1000,change_um=change,translation_bound_um=bound,
            exceeds_bound_by_more_than_parent_numeric_reserve=abs(change)>bound+0.01))
out=D/'paired_distance_changes.csv'
with out.open('x',encoding='utf-8-sig',newline='') as f:
    w=csv.DictWriter(f,fieldnames=all_scores[0]);w.writeheader();w.writerows(all_scores)
info={}
for relation in relations:
    sub=[x for x in all_scores if x['relation']==relation]
    info[relation]=dict(min_change_um=min(r['change_um'] for r in sub),max_change_um=max(r['change_um'] for r in sub),
           smallest_sampled_mm=min(min(r['nominal_fingers_mm'],r['source_fingers_mm']) for r in sub))
meta=j(fcl/'fcl_metadata.json')
save(D/'paired_sample_receipt.json',dict(status='OFFLINE_SAMPLED',new_static_fcl_states=len(rows),
     paired_states=len(pairs),trajectory_rows=sorted({k[0] for k in pairs}),corners_per_row=64,nominal_per_row=1,
     sampled_disallowed_collisions=sum(r['collision']!='false' for r in rows),samples_outside_joint_limits=sum(r['bounds']!='true' for r in rows),
     bound_excesses=sum(x['exceeds_bound_by_more_than_parent_numeric_reserve'] for x in all_scores),relations=info,
     parent_numerical_reserve_m=1e-8,planning_permission=meta['planning_permission'],hardware=meta['hardware_connected'],
     input_hash=sha(D/'sample_plan.json'),results_hash=sha(fcl/'fcl_rows.csv'),wall_seconds=receipt['wall_sec'],
     source_changed=receipt['source_changed'],same_original_scene_and_ACM=True,endpoint_queries=0,
     operation='inspect_archived_or_counterfactual_states',scope='Fixed source-offset geometry at interior rows. No full finger error certificate, source state import, or A/W/B admission.',
     first_launch='Input file manifest used a relative path; process stopped before native query. Retained original preflight; only path resolution changed.'))
