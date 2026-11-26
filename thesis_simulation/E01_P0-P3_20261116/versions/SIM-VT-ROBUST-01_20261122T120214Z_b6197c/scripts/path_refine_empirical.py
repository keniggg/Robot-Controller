"""Refine unresolved time × observed-error cells; stop at an exact counterexample or bounded proof."""
import csv,gzip,json,os,sys
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from path_robust import DIAG,ROOT,OUT,S,RAD,FIELDS,FACTOR,read,ref,save,sha,launch,EXE
from path_native_grid import query_many,trace_q6
import numpy as np

def cover(label,out):
    pa=OUT/('path_'+label);pre=ROOT/'collision_analysis'/('path_robust_'+label);sec=ROOT/'collision_analysis'/('path_section_'+label)
    with np.load(pa/'offline_reference.npz') as x:q=x['q8'];ts=x['time_s'];phase=x['phase']
    with np.load(S) as x:E=x['e6'];steps=x['local_step']
    with np.load(pre/'coverage_empirical.npz') as x:old=x['lower_m']
    with np.load(pre/'coverage_map.npz') as x:membership=x['empirical_error_to_cluster'];centers=x['cluster_center_rows']
    check=read(sec/'empirical_section.json')
    with np.load(sec/'all_22835.npz') as x:full=x['distance_m'];assert np.array_equal(x['physical_local_step'],steps)
    base=int(check['ref_index']);oldbad=np.any(old[:,:2]<=0,axis=1)
    ix=np.flatnonzero(oldbad);seg=next(s for s in read(pa/'segments.json') if s['phase']=='move_B')
    assert all(phase[ix]=='move_B') and np.all(ix>=seg['begin_index']) and np.all(ix<seg['begin_index']+seg['count'])
    assert len(E)==22835
    groups={};splits={};gmeta=[]
    def group(ids,ident=None):
        gid=len(groups);m=E[ids]; lo=m.min(0);hi=m.max(0)
        e=int(ids[np.argmin(abs(m-(lo+hi)/2)@RAD)]) if ident is None else int(ident)
        rad=float((abs(m-E[e])@RAD).max())
        groups[gid]=(ids,e,rad,int(np.argmax((hi-lo)*RAD)),full[ids].min(0))
        gmeta.append(dict(group=gid,count=len(ids),empirical_center_local_step=int(steps[e]),weighted_radius_m=rad,ids_sha256=__import__('hashlib').sha256(np.array(ids,dtype='<i4').tobytes()).hexdigest()))
        return gid
    def split(g):
        if g in splits:return splits[g]
        ids,e,rad,j,_=groups[g];order=ids[np.argsort(E[ids,j],kind='stable')];mid=len(ids)//2
        children=(group(order[:mid]),group(order[mid:]));splits[g]=children
        gmeta[g].update(split_axis=j,children=list(children));return children
    roots=[group(np.flatnonzero(membership==k),centers[k]) for k in range(len(centers))]
    def pos(x):
        u=(float(x)-seg['begin_index'])/seg['count'];assert 0<=u<=1
        s=u**3*(10+u*(-15+6*u))
        return np.asarray(seg['from_q'])+s*(np.subtract(seg['to_q'],seg['from_q']))
    def movement(a,b,anchor):
        # Each joint follows the same monotone quintic fraction, so both endpoint comparisons
        # bound the whole interval, including its half-step margins even when anchor lies outside it.
        return max(float(abs(pos(a-.5)-q[anchor,:6])@RAD),float(abs(pos(b+.5)-q[anchor,:6])@RAD))
    def bound(d,margin):
        lo=d-margin*FACTOR-1e-8
        # A positive global world lower also bounds every particular world pair.
        lo[2:]=np.maximum(lo[2:],lo[0])
        return lo
    cuts=np.split(ix,np.flatnonzero(np.diff(ix)!=1)+1)
    queue=[]
    for contiguous in cuts:
        for start in range(int(contiguous[0]),int(contiguous[-1])+1,32):
            end=min(start+31,int(contiguous[-1]))
            queue.extend((start,end,r) for r in roots)
    counts=np.zeros(len(q),int); minima=np.full_like(old,np.inf)
    events=[];hits=[];cache={};actual_queries=0; budget=55000; pending=[]; leaves=[]
    def passed(a,b,g,f,method,c,e,tspan,raw):
        counts[a:b+1]+=len(groups[g][0]);minima[a:b+1]=np.minimum(minima[a:b+1],f)
        leaves.append([a,b,g,method,c,int(steps[e]),tspan,*f.tolist(),*raw.tolist()])
    for depth in range(34):
        if not queue or hits:break
        needs=[];new=[]
        for a,b,g in queue:
            ids,e,rad,j,full_min=groups[g]
            w=movement(a,b,base)
            lo=bound(full_min,w)
            if np.min(lo[:2])>0:
                passed(a,b,g,lo,'exact_section_transfer',base,e,w,full_min);continue
            c=(a+b)//2;span=movement(a,b,c);needs.append((a,b,g,c,e,span))
        query_keys=list(dict.fromkeys((c,e) for _,_,_,c,e,_ in needs if (c,e) not in cache))
        if actual_queries+len(query_keys)>budget:
            pending=[(a,b,g) for a,b,g,_,_,_ in needs];break
        if query_keys:
            qp=trace_q6(np.array([q[c,:6]+E[e] for c,e in query_keys]));d,pair,bd,contacts=query_many(qp,2);actual_queries+=len(query_keys)
            assert bd.all()
            for i,(c,e) in enumerate(query_keys):
                cache[(c,e)]=(d[i],pair[i],contacts[i])
                if contacts[i]:hits.append(dict(phase=str(phase[c]),ref_index=c,time_s=float(ts[c]),error_local_step=int(steps[e]),q8=qp[i].tolist(),error=E[e].tolist(),contacts=contacts[i]))
            if hits:pending=[(a,b,g) for a,b,g,_,_,_ in needs];break
        for a,b,g,c,e,span in needs:
            ids,ei,rad,j,_=groups[g];raw,_,_=cache[(c,e)]
            lo=bound(raw,rad+span)
            if np.min(lo[:2])>0:passed(a,b,g,lo,'time_error_cell',c,e,span,raw)
            elif (b>a) and (span>rad or len(ids)==1):
                mid=(a+b)//2;new.extend([(a,mid,g),(mid+1,b,g)])
            elif len(ids)>1:
                u,v=split(g);new.extend([(a,b,u),(a,b,v)])
            else:
                # One complete error state at one exact 2-ms reference. Raw no-contact can still
                # leave its continuous half-step unresolved; preserve this cell.
                pending.append((a,b,g))
        events.append(dict(level=depth,active=len(queue),native_new=len(query_keys),pending_next=len(new),native_cumulative=actual_queries,direct_collision=len(hits)))
        save(out/('progress_%02d.json'%depth),events[-1]);queue=new
    else:pending.extend(queue)
    with gzip.open(out/'positive_leaf_certificates.csv.gz','wt') as fi:
        w=csv.writer(fi);w.writerow(['start_ref','end_ref','group','method','centre_reference','representative_physical_step','center_time_motion_m']+['lower_'+n for n in FIELDS]+['observed_'+n for n in FIELDS]);w.writerows(leaves)
    save(out/'group_membership_recipe.json',dict(roots=roots,base_membership=ref(pre/'coverage_map.npz'),root_centers_frozen=True,partition='stable ascending chosen error axis, splitting off first floor(n/2), indices in recorded order',groups=gmeta))
    keys=list(cache)
    if keys:
        qids=[k[0] for k in keys];eids=[k[1] for k in keys]
        np.savez_compressed(out/'native_centres.npz',reference_index=qids,physical_error_local_step=steps[eids],distance_m=np.array([cache[k][0] for k in keys]),nearest_pairs=np.array([cache[k][1] for k in keys]))
    done=counts==len(E);total=old.copy();total[done]=np.maximum(total[done],minima[done]);bad=np.any(total[:,:2]<=0,axis=1)
    np.savez_compressed(out/'every_reference.npz',lower_m=total,positive_error_members_covered_per_index=counts,coarse_initially_uncertain=oldbad,still_unresolved=bad,phase=phase,t_s=ts,fields=FIELDS)
    summary=dict(passed_entire_empirical=bool(not np.any(bad) and not hits),empirical_collision_witness=hits[:1],observed_collision_count=len(hits),bottleneck_exact_section=check,new_direct_fcl=actual_queries,exact_section_rows=len(full),adaptive_budget=budget,initial_nonpositive_rows=len(ix),certified_after_refinement=int(np.sum(done & oldbad)),remaining_uncertain_rows=int(np.sum(bad)),remaining_ranges=[(int(g[0]),int(g[-1])) for g in np.split(np.flatnonzero(bad),np.flatnonzero(np.diff(np.flatnonzero(bad))!=1)+1) if len(g)],
        cells_remaining=len(pending),complete_coverage_coarse_fallback=True,fields=FIELDS,lower_m=total.min(0).tolist(),limiting_row=total.argmin(0).tolist(),group_count=len(groups),positive_leaves=len(leaves),steps_new=0,method='exact temporal transfer from full FCL slice, then adaptive deterministic splitting of empirical memberships and monotone quintic time. All audited source IDs kept.')
    save(out/'refinement.json',summary)
if __name__=='__main__':
    mode,label=sys.argv[1:3];p=OUT/('path_'+label);pre=ROOT/'collision_analysis'/('path_robust_'+label);se=ROOT/'collision_analysis'/('path_section_'+label)
    if mode=='launch':
        launch('path_refined',label,Path(__file__).resolve(),[D/'path_robust.py',D/'path_plan.py',D/'path_native_grid.py',D/'endpoint_native.py',DIAG/'source_snapshot/candidate_planning.py',EXE,S,p/'offline_reference.npz',p/'segments.json',pre/'coverage_empirical.npz',pre/'coverage_map.npz',se/'all_22835.npz',se/'empirical_section.json'])
    else:
        assert os.environ['INTEGRATED_SANDBOX']=='1';cover(label,Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))

