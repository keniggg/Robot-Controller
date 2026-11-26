"""Finish only single-history, single-grid-cell residuals by sub-step evaluation of the actual quintic."""
import csv,gzip,json,sys,os
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from path_robust import DIAG,ROOT,OUT,S,RAD,FIELDS,FACTOR,read,ref,save,sha,launch,EXE
from path_native_grid import query_many,trace_q6
import numpy as np
def run(label,out):
    pa=OUT/('path_'+label);r0=ROOT/'collision_analysis'/('path_refined_'+label);coarse=ROOT/'collision_analysis'/('path_robust_'+label)
    with np.load(S) as x:E=x['e6'];steps=x['local_step']
    with np.load(coarse/'coverage_map.npz') as x:mem=x['empirical_error_to_cluster']
    with np.load(r0/'every_reference.npz') as x:low=x['lower_m'];uncovered=x['still_unresolved'];counts=x['positive_error_members_covered_per_index'];phase=x['phase'];ts=x['t_s']
    ix=np.flatnonzero(uncovered);idxset=set(ix.tolist())
    with np.load(pa/'offline_reference.npz') as x:refq=x['q8']
    r=read(r0/'group_membership_recipe.json');groups={}
    for j,root in enumerate(r['roots']):groups[root]=np.flatnonzero(mem==j)
    for g in r['groups']:
        k=g['group'];ids=groups[k]
        assert __import__('hashlib').sha256(np.asarray(ids,dtype='<i4').tobytes()).hexdigest()==g['ids_sha256']
        if 'children' in g:
            ordered=ids[np.argsort(E[ids,g['split_axis']],kind='stable')];mid=len(ids)//2;u,v=g['children'];groups[u]=ordered[:mid];groups[v]=ordered[mid:]
    pending={int(k):np.ones(len(E),dtype=bool) for k in ix}; lower={int(k):np.full(6,np.inf) for k in ix}
    with gzip.open(r0/'positive_leaf_certificates.csv.gz','rt') as fp:
        for row in csv.DictReader(fp):
            a,b,g=map(int,(row['start_ref'],row['end_ref'],row['group']))
            rr=[k for k in idxset if a<=k<=b]
            if not rr:continue
            ll=np.array([float(row['lower_'+f]) for f in FIELDS])
            for k in rr:
                pending[k][groups[g]]=False;lower[k]=np.minimum(lower[k],ll)
    needs=[(k,int(e)) for k in ix for e in np.flatnonzero(pending[int(k)])]
    assert all(pending[int(k)].sum()==len(E)-counts[k] for k in ix)
    seg=next(j for j in read(pa/'segments.json') if j['phase']=='move_B');start=seg['begin_index'];duration=seg['count']
    orig=np.array(seg['from_q']);delta=np.subtract(seg['to_q'],orig)
    def pos(t):
        u=(t-start)/duration;return orig+u**3*(10+u*(-15+6*u))*delta
    initial=len(needs);witness=[];queries=0;records=[];solved=[]
    # Each subdivision retains the full original 2-ms interval from k-0.5 to k+0.5.
    budget=50000
    for n in (2,4,8,16,32,64):
        if not needs or queries+len(needs)*n>budget:break
        next_needs=[];qt=[];centres=[];es=[];half=[]
        for k,e in needs:
            for j in range(n):
                a=k-.5+j/n;b=k-.5+(j+1)/n;c=(a+b)/2;qc=pos(c)
                er=max(abs(pos(a)-qc)@RAD,abs(pos(b)-qc)@RAD)
                qt.append(qc+E[e]);centres.append(c);es.append(e);half.append(er)
        qq=trace_q6(np.array(qt));v=query_many(qq,2);raw,pairs,bounds,hits=v;assert bounds.all()
        half=np.array(half);ls=raw-half[:,None]*FACTOR-1e-8
        ls[:,2:]=np.maximum(ls[:,2:],ls[:,:1]);queries+=len(qq)
        np.savez_compressed(out/('subdivision_%02d.npz'%n),ref_fraction=np.array(centres),historical_local_step=steps[es],q8=qq,field_values_m=raw,half_interval_surface_motion_m=half,continuous_lower_m=ls,nearest_pairs=np.array(pairs),fields=FIELDS)
        for i,(k,e) in enumerate(needs):
            block=slice(i*n,(i+1)*n);report=ls[block].min(0)
            if any(x for x in hits[block]):
                j=next(j for j in range(i*n,(i+1)*n) if hits[j])
                witness.append(dict(parent_ref=int(k),fractional_ref=centres[j],historical_local_step=int(steps[e]),perturbation_rad=E[e].tolist(),q8=qq[j].tolist(),time_s=centres[j]*.002,contacts=hits[j]))
            elif min(report[:2])>0:
                lower[int(k)]=np.minimum(lower[int(k)],report);solved.append((int(k),e,n,report.tolist()))
            else:next_needs.append((k,e))
        records.append(dict(subdivision=n,checked_nodes=len(qq),remaining=len(next_needs),collision_count=len(witness)))
        needs=next_needs
        if witness:break
    missing={int(k) for k,e in needs}|{w['parent_ref'] for w in witness}
    for k in ix:
        if int(k) not in missing:low[k]=np.maximum(low[k],lower[int(k)])
    remaining=np.any(low[:,:2]<=0,axis=1);passed=bool(not witness and not remaining.any())
    np.savez_compressed(out/'substep_complete_empirical.npz',lower_m=low,unresolved=remaining,phase=phase,time_s=ts,fields=FIELDS)
    with gzip.open(out/'solved_residual_cells.jsonl.gz','wt')as f:
        for k,e,n,lo in solved:f.write(json.dumps(dict(ref=k,actual_source_step=int(steps[e]),n=n,lower_m=lo))+'\n')
    save(out/'final_empirical.json',dict(all_source_error_members_at_every_reference=22835,empirical_complete_continuous_pass=passed,raw_proven_collision_witness=witness[:1],new_substep_queries=queries,initial_residual_cells=initial,initial_residual_times=len(ix),remaining_residual_cells=len(needs),remaining_uncertain_time_rows=int(remaining.sum()),remaining_time_index=np.flatnonzero(remaining).tolist(),new_native_budget=budget,levels=records,min_lower_m=low.min(0).tolist(),fields=FIELDS,limiting_ref=low.argmin(0).tolist(),whole_route_error_time_combinations=len(low)*len(E),collection='actual historical six-axis vectors; frozen nominal fingers and settled target',previous_stage=ref(r0/'refinement.json'),fractional_positions_are_offline_static=True))
if __name__=='__main__':
    mode,label=sys.argv[1:3];pa=OUT/('path_'+label);r0=ROOT/'collision_analysis'/('path_refined_'+label);coarse=ROOT/'collision_analysis'/('path_robust_'+label)
    if mode=='launch':
        launch('path_substep',label,Path(__file__).resolve(),[D/'path_robust.py',D/'path_plan.py',D/'path_native_grid.py',D/'endpoint_native.py',DIAG/'source_snapshot/candidate_planning.py',EXE,S,pa/'offline_reference.npz',pa/'segments.json',r0/'every_reference.npz',r0/'group_membership_recipe.json',r0/'positive_leaf_certificates.csv.gz',coarse/'coverage_map.npz'])
    else:
        assert os.environ['INTEGRATED_SANDBOX']=='1';run(label,Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))

