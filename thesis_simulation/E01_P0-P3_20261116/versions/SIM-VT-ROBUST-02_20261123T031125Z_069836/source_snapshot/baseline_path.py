"""Reconstruct errors and the final empirical time envelopes from immutable numerical evidence."""
import csv,gzip,itertools,shutil
from collections import Counter
import numpy as np
from baseline_io import D,R,C,L,GR,T,P,PATH,rd,save,writecsv,sha,verified

def errors():
    zz=np.load(R/'error_sets/sets.npz',allow_pickle=False)
    cfg=rd(T/'candidate_trajectories/error_bounds.json');ref=np.load(P/'plans/native_formal_reference.npz')['refs']
    st=[];es=[];ts=[]
    with (P/'raw/physics/formal_001/physics_trace.jsonl').open() as f:
        for i,line in enumerate(f):
            v=__import__('json').loads(line);assert i==v['step'] and np.array_equal(v['ctrl'],ref[i])
            if i:
                st.append(v['source_step']);es.append(np.asarray(v['qpos'][:6])-ref[i,:6]);ts.append(v['simulation_time_s'] if 'simulation_time_s' in v else v['time'])
    e=np.array(es);n=len(e);assert n==22835 and np.array_equal(e,zz['e6'])
    assert np.array_equal(st,zz['source_step']) and np.allclose(ts,zz['time'],atol=1e-12,rtol=0) and np.array_equal(zz['local_step'],np.arange(1,1+n))
    idx=np.array([r['step'] for r in cfg['representative_source_rows']]);lo=e.min(0);hi=e.max(0)
    single=np.zeros((12,6));single[np.arange(12),np.repeat(np.arange(6),2)]=np.stack((lo,hi),axis=1).ravel()
    corners=np.array(list(itertools.product(*zip(lo,hi))))
    for k,v in dict(lo=lo,hi=hi,single=single,corners=corners,sampled=e[idx-1],sampled_steps=idx).items():assert np.array_equal(v,zz[k])
    shutil.copyfile(R/'error_sets/sets.npz',D/'error_sets/sets.npz')
    assert sha(D/'error_sets/sets.npz')==sha(R/'error_sets/sets.npz')
    save(D/'error_sets/source_recheck.json',dict(n=n,physical_sources=1,boundary_row_excluded=0,all_6joint_values_bit_exact=True,fingers_m=[-.025,.025],lo_rad=lo.tolist(),hi_rad=hi.tolist(),
         empirical_combinations_on_any_marginal_corner=int(sum(np.any(np.all(e==v,axis=1)) for v in corners)),registered_source_indices=idx.tolist(),limits_on_composition='synchronized rows are samples; box product and interiors are synthetic geometric stress conditions',source_trace_sha256=sha(P/'raw/physics/formal_001/physics_trace.jsonl'),sets_npz_sha256=sha(D/'error_sets/sets.npz')))
    return zz
def empirical(E):
    src=C/('path_substep_'+L);rf=C/('path_refined_'+L)
    base=np.load(rf/'every_reference.npz')
    coarse=np.load(GR/'coverage_map.npz');G=rd(rf/'group_membership_recipe.json')
    seg=rd(PATH/'segments.json')[-1];a=np.array(seg['from_q']);b=np.array(seg['to_q']);assert seg['phase']=='move_B'
    def qfrac(i):
        s=(i-seg['begin_index'])/seg['count']
        return a+(s**3*(10+s*(-15+6*s)))[:,None]*(b-a)
    fine=np.load(src/'subdivision_02.npz');fr=fine['ref_fraction'];p=fr.round().astype(int);dt=fine['historical_local_step']-1
    radius=np.array(rd(GR/'summary.json')['joint_radius_m'])
    qs=qfrac(fr);assert np.allclose(qs+E['e6'][dt],fine['q8'][:,:6],rtol=0,atol=2e-14)
    reach=np.maximum(abs(qs-qfrac(fr-.25))@radius,abs(qs-qfrac(fr+.25))@radius)
    assert np.max(abs(reach-fine['half_interval_surface_motion_m']))<1e-14
    low=fine['field_values_m']-reach[:,None]*np.array([1,2,1,1,1,1])-1e-8
    low[:,2:]=np.maximum(low[:,2:],low[:,:1])
    assert np.max(abs(low-fine['continuous_lower_m']))<1e-14
    # Both quarter-offset observations make one residual reference/member cell complete.
    assert np.array_equal(p[::2],p[1::2]) and np.array_equal(dt[::2],dt[1::2])
    assert np.allclose(fr[::2]+.25,p[::2]) and np.allclose(fr[1::2]-.25,p[1::2])
    base_low=base['lower_m'].copy();ix=np.flatnonzero(base['still_unresolved']);fields=base['fields'].tolist();z=base_low.shape[1]
    assert len(ix)==29 and len(fr)==3386 and len(set(zip(p[::2],dt[::2])))==1693
    groups={g:np.flatnonzero(coarse['empirical_error_to_cluster']==j) for j,g in enumerate(G['roots'])}
    import hashlib
    for g in G['groups']:
        ids=groups[g['group']]; assert hashlib.sha256(ids.astype('<i4').tobytes()).hexdigest()==g['ids_sha256']
        if 'children' in g:
            order=ids[np.argsort(E['e6'][ids,g['split_axis']],kind='stable')];mid=len(order)//2;one,two=g['children'];groups[one]=order[:mid];groups[two]=order[mid:]
    got={k:np.zeros((len(E['e6']),),bool) for k in ix};cert={k:np.full(z,np.inf) for k in ix};origin={}
    for v in csv.DictReader(gzip.open(rf/'positive_leaf_certificates.csv.gz','rt')):
        i,j,g=map(int,(v['start_ref'],v['end_ref'],v['group']))
        reach_ix=ix[(ix>=i)&(ix<=j)]
        if not len(reach_ix):continue
        bound=np.array([float(v['lower_'+n]) for n in fields]);ids=groups[g]
        for k in reach_ix:
            got[k][ids]=True
            if bound[0]<cert[k][0]:origin[int(k)]=dict(first_ref=i,last_ref=j,group=g,group_size=len(ids),centre_reference=int(v['centre_reference']),witness_error_local_step=int(v['representative_physical_step']),method=v['method'],direct_world_m=float(v['observed_world']),group_and_time_deduction_m=float(v['observed_world'])-bound[0],certified_world_m=float(bound[0]))
            cert[k]=np.minimum(cert[k],bound)
    for k in ix:
        mask=p[::2]==k;res=dt[::2][mask];assert set(res)==set(np.flatnonzero(~got[k]))
        vals=low[p==k].min(0)
        if vals[0]<cert[k][0]:origin[int(k)]={'method':'microinterval centre minus remainder','certified_world_m':float(vals[0])}
        base_low[k]=np.maximum(base_low[k],np.minimum(cert[k],vals))
    final=np.load(src/'substep_complete_empirical.npz')
    assert np.max(abs(base_low-final['lower_m']))<3e-14 and (base_low[:,:2]>0).all()
    k=int(np.argmin(base_low[:,0]));assert k==34356
    return base_low,dict(ref=k,time_s=float(final['time_s'][k]),world_lower_m=float(base_low[k,0]),self_lower_whole_path_m=float(base_low[:,1].min()),limiting_leaf=origin.get(k),matched_time_error_pairs=len(base_low)*len(E['e6']),residual_member_cells=1693,subcentre_rows=3386,rebuilt_every_reference=True,nominal_period_s=.002,lower_bound_is_contact_depth=False)
def main():
    verified();E=errors();emp,receipt=empirical(E)
    home=C/('path_grid2_'+L);nom=np.load(home/'nominal_each_2ms.npz');un=np.load(home/'nominal_unique.npz');N=nom['distance_m'];nearest=un['nearest_pairs'][un['nearest_lookup']][nom['unique_query_index']]
    q=np.load(PATH/'offline_reference.npz');ts=q['time_s'];phase=q['phase'];n=len(ts);assert n==36758 and np.array_equal(q['step'],np.arange(n))
    assert np.array_equal(phase,nom['phase']) and np.array_equal(N,un['distance_m'][nom['unique_query_index']]) and np.all(nom['within_bounds'])
    F=nom['fields'].tolist()
    sets={'empirical':emp}
    for name in ('single','corners','joint_box'):
        sets[name]=np.load(GR/('coverage_'+name+'.npz'))['lower_m']
    allrows=list(csv.DictReader(gzip.open(C/'path_per_point_SMALL_CORRECTION_final.csv.gz','rt')))
    assert len(allrows)==n
    for col,v in enumerate(F):
        assert np.array_equal(N[:,col],[float(r['nominal_'+v+'_m']) for r in allrows])
        for name,mat in sets.items():assert np.allclose(mat[:,col],[float(r[name+'_'+v+'_lower_m']) for r in allrows],rtol=0,atol=3e-14)
    probes={}
    for name in ('corners','joint_box'):
        dat=np.load(GR/('probe_'+name+'.npz'));idx=dat['center_time_index'];dist=dat['distance_m'];counter=Counter()
        for ii,ds in zip(idx,dist):counter[int(ii)]+=int(ds[0]<0 or ds[1]<0)
        probes[name]=counter
    holdrows=[];scopes={k:np.flatnonzero(phase==k) for k in ('hold_A','move_B','hold_B')}
    scopes.update({'requested_33993_36090':np.arange(33993,36091),'whole_path':np.arange(n)})
    for stage,ids in scopes.items():
        for name,val in [('nominal',N)]+list(sets.items()):
            i=int(ids[np.argmin(val[ids,0])]);row=dict(stage=stage,error_set=name,first_index=int(ids[0]),last_index=int(ids[-1]),rows=len(ids),limiting_reference=i,limiting_s=float(ts[i]),num_rows_without_strictly_positive_world=int((val[ids,0]<=0).sum()))
            row.update({x+'_minimum_m':float(val[ids,j].min()) for j,x in enumerate(F)})
            holdrows.append(row)
    writecsv(D/'collision_analysis/baseline_stage_bounds.csv',holdrows)
    window=[]
    for i in range(33993,36091):
        r=allrows[i].copy();r.update({f'q{k+1}':float(v) for k,v in enumerate(q['q8'][i])});r['nominal_closest_world_pair']=str(nearest[i,0])
        for name,ct in probes.items():r['direct_'+name+'_collision_probe_count']=ct.get(i,None)
        window.append(r)
    writecsv(D/'collision_analysis/baseline_risk_window.csv',window)
    receipt.update(dict(window_first=33993,window_last=36090,inclusive_rows=len(window),baseline_indices_zero_based=True,native_rows_total_trajectory=n,from_A_start_to_end=np.flatnonzero(phase=='hold_A')[[0,-1]].tolist(),from_B_start_to_end=np.flatnonzero(phase=='hold_B')[[0,-1]].tolist(),first_corner_counterexample_outside_requested_window=33952))
    save(D/'results/baseline_path.json',receipt)
if __name__=='__main__':main()
