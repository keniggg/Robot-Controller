"""Partition finite geometric candidates for same-source FCL, retaining geometry rejection reasons."""
import concurrent.futures
import csv
import json
import os
import subprocess
import sys
from pathlib import Path
from native_pair_routes import ROOT, HERE, SOURCE, read, ref, save, sha

G=ROOT/'geometry'
SELF=Path(__file__).resolve()


def csvrows(name,key):
    with (G/name).open() as f:
        return {row[key]:row for row in csv.DictReader(f)}


def main():
    known=read(G/'finalists.json'); qa=known['A_q_rad']; aid=known['A_id']
    A=read(G/'A_exploration_poses.json'); B=read(G/'B_candidate_details.json')
    ar=csvrows('A_search.csv','candidate_id'); br=csvrows('B_search.csv','id')
    fine=read(G/'refinement.json'); assert fine['A_q_rad']==qa
    prior={aid:'fcl_main_A_pairs',**{c['candidate_id']:'fcl_B_branches' for c in known['candidates']}}
    ledger=[];unseen=[]
    for name,data in A.items():
        a=ar[name]
        eligible=all(a[k]=='True' for k in ('near_limit','static_clear','stable_A'))
        ledger.append(dict(id=name,role='A',q=data['q_rad'],geometry_eligible=eligible,
            strategy='start→candidate' if eligible else 'ENDPOINT_ONLY',source_reason=a['reason'],
            prior=prior.get(name),edge=['start',name] if eligible else None))
    for name,data in B.items():
        b=br[name]
        exact=b['strict_similarity']=='True' and b['mode'].startswith('strict_')
        oper=b['all101_B90']=='True' and b['mode'].startswith('operational_')
        eligible=(exact or oper) and b['within_limits']=='True' and b['contact_clear']=='True'
        ledger.append(dict(id=name,role='B',q=data['q_rad'],geometry_eligible=eligible,
            strategy='A→candidate' if eligible else 'ENDPOINT_ONLY',source_reason=b['reason'],prior=prior.get(name),
            edge=['A',name] if eligible else None))
    ledger.append(dict(id=fine['candidate_id'],role='B',q=fine['q_rad'],geometry_eligible=True,
            strategy='A→candidate',source_reason='single declared strict boundary refinement',prior=None,edge=['A',fine['candidate_id']]))
    seen={}
    for x in ledger:
        if not x['prior']:
            key=tuple(x['q'])
            if key in seen:
                x['same_q_as']=seen[key]
            else:
                seen[key]=x['id'];unseen.append(x)
    eligible=[x for x in unseen if x['edge']]
    other=[x for x in unseen if not x['edge']]
    buckets=[[] for _ in range(5)]
    loads=[0]*5
    for x in sorted(eligible,key=lambda x:0 if x['id']==fine['candidate_id'] else 1)+other:
        i=loads.index(min(loads));buckets[i].append(x)
        loads[i]+=4 if x['role']=='A' and x['edge'] else 3 if x['edge'] else 1
        x['shard']='batch%02d'%i
    executable=ROOT/'source_snapshot/native_batch_routes.py'
    original=(ROOT/'source_snapshot/native_pair_routes.py').read_text()
    old='str(min(os.sched_getaffinity(0)))'; assert original.count(old)==1
    executable.write_text(original.replace(old,"str(specs['cpu'])"))
    sources=[G/f for f in ['finalists.json','A_search.csv','B_search.csv','A_exploration_poses.json','B_candidate_details.json','refinement.json']]
    cpus=sorted(os.sched_getaffinity(0));assert len(cpus)>=7
    for index,bucket in enumerate(buckets):
        label='batch%02d'%index
        positions={x['id']:x['q'] for x in bucket}
        if any(x['role']=='B' and x['edge'] for x in bucket):
            positions={'A':qa,**positions}
        save(ROOT/'configs'/('native_routes_'+label+'.json'),dict(label=label,cpu=cpus[index+2],positions=positions,
            edges=[x['edge'] for x in bucket if x['edge']],measured_source=ref(SOURCE),geometric_sources=[ref(s) for s in sources],
            requested_control=False,unreviewed_geometries_not_planned=True))
    save(ROOT/'configs/native_candidate_ledger.json',dict(total_rows=len(ledger),A_geometry_rows=len(ar),A_recovered=len(A),
        preregistered_source_files=[ref(x) for x in sources],shards=5,cpu_ids=cpus[2:7],records=ledger,
        missing_arm_solutions=sorted(set(ar)-set(A)),terminal_and_window_strict_roles_distinct=True))
    def task(index):
        label='batch%02d'%index
        argv=[sys.executable,'-B',str(executable),'launch',label]
        with (ROOT/'plans'/('process_'+label+'.log')).open('xb') as f:
            p=subprocess.run(argv,stdout=f,stderr=subprocess.STDOUT,timeout=540,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'})
        return label,p.returncode
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(buckets)) as pool:
        completed=list(pool.map(task,range(len(buckets))))
    save(ROOT/'plans/nominated_batch_exit.json',dict(exits=completed))
    if any(code for label,code in completed):
        raise RuntimeError(str(completed))


if __name__=='__main__':
    main()

