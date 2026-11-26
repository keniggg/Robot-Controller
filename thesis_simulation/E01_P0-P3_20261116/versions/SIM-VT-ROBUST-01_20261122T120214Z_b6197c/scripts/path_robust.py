"""Complete time × error-set coverage using FCL samples and rigid displacement certificates."""
import csv,json,os,sys
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from path_native_grid import query_many,dump_raw,trace_q6,FIELDS,RAD,ROOT,OUT,ACT,S,read,ref,save,sha,launch,EXE
DIAG=ROOT.parent/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
# Archive radii were derived on the settled measured finger positions. Nominal open positions
# can lengthen a descendant lever by at most the sum of absolute prismatic-state changes.
_finger_state=read(ACT/'audit/init/independent_camera_settled/observed_start.json')
_radius_finger_padding=float(np.abs(np.subtract(_finger_state['qpos'][6:8],[-.025,.025])).sum())
RAD=RAD+_radius_finger_padding
GROUPS=['empirical','single','corners','joint_box']
FACTOR=np.array([1.,2.,1.,1.,1.,1.])
def error_groups():
    with np.load(S) as z:
        E=z['e6']; single=z['single']; corners=z['corners']; lo=z['lo'];hi=z['hi'];steps=z['local_step']
    # Weighted L1 clustering uses actual vectors as centres and explicitly covers every member.
    n=16;centers=[int(np.argmax(abs(E)@RAD))];ds=np.full(len(E),np.inf); member=np.zeros(len(E),int)
    for i in range(n):
        dist=np.abs(E-E[centers[i]])@RAD
        best=dist<ds;member[best]=i;ds=np.minimum(ds,dist)
        if i<n-1:centers.append(int(np.argmax(ds)))
    assert len(set(centers))==n
    data={};data['empirical']=(E[centers],np.array([ds[member==k].max() for k in range(n)]),np.array([steps[k] for k in centers]))
    data['single']=(single,np.zeros(12),np.arange(12))
    data['corners']=(corners,np.zeros(64),np.arange(64))
    # Partition the entire rectangular set, including its interior; do not treat checking corners as a proof.
    cells=[(lo,hi)]
    for _ in range(4):
        nxt=[]
        for a,b in cells:
            j=int(np.argmax((b-a)*RAD)); mid=(a[j]+b[j])/2;h=b.copy();l=a.copy();h[j]=mid;l[j]=mid
            nxt.extend([(a,h),(l,b)])
        cells=nxt
    ca=np.array([c[0] for c in cells]);cb=np.array([c[1] for c in cells])
    data['joint_box']=((ca+cb)/2,((cb-ca)/2)@RAD,np.arange(len(cells)))
    baseline=dict(empirical=float(np.max(abs(E)@RAD)),single=float(np.max(abs(single)@RAD)),corners=float(np.max(abs(corners)@RAD)),joint_box=float(np.maximum(abs(lo),abs(hi))@RAD))
    return data,baseline,dict(empirical_error_to_cluster=member,cluster_center_rows=centers,source_error_local_step=steps,cell_low=ca,cell_high=cb)


def path_coverage(label,out):
    p=OUT/('path_'+label); prev=ROOT/'collision_analysis'/('path_grid2_'+label)
    assert read(prev/'isolation_result.json')['passed']
    with np.load(p/'offline_reference.npz',allow_pickle=False) as u:q=u['q8'];phase=u['phase'];time=u['time_s']
    with np.load(prev/'nominal_each_2ms.npz',allow_pickle=False) as u:assert np.array_equal(u['phase'],phase);nom=u['distance_m']
    cfg,naive,members=error_groups()
    starts=np.r_[0,np.where(phase[:-1]!=phase[1:])[0]+1];ends=np.r_[starts[1:],len(q)]
    grid=[];owner=np.empty(len(q),int);startrow=[];endrow=[];qN=q[:,:6]
    # Size of temporal cells is finite and predeclared, including every stopped segment.
    # A block never straddles a polynomial or a phase boundary.
    iv=read(p/'segments.json')
    turns=sorted(set(map(int,np.r_[starts,ends,[i['begin_index'] for i in iv],[i['begin_index']+i['count'] for i in iv]])))
    half=np.zeros(len(q))
    for i in iv:
        a=i['begin_index'];b=a+i['count'];half[max(0,a-1):min(len(q),b+1)]=np.maximum(half[max(0,a-1):min(len(q),b+1)],float(RAD@i['vmax'])*.001)
    for a,b in zip(turns,turns[1:]):
        if a==b:continue
        if np.array_equal(q[a],q[b-1]):parts=[(a,b)]
        else:parts=[(k,min(k+64,b)) for k in range(a,b,64)]
        for l,h in parts:
            j=len(grid);grid.append((l+h-1)//2);owner[l:h]=j;startrow.append(l);endrow.append(h)
    grid=np.array(grid); assert np.array_equal(np.r_[startrow[0],endrow[:-1]],startrow) and endrow[-1]==len(q)
    motion=np.abs(qN-qN[grid[owner]])@RAD
    baseline={k:nom-naive[k]*FACTOR-(half[:,None]*FACTOR)-1e-8 for k in GROUPS}
    # Every time index gets a bound even when far from obstacles and no additional query is needed.
    near=np.array([np.min(baseline['joint_box'][l:h,:])<.003 for l,h in zip(startrow,endrow)])
    # Identical stationary centres share a query e.g. start hold and bridge index zero.
    selected=np.flatnonzero(near);active=grid[selected];results={}
    group_min=[];witness=[]
    for name in GROUPS:
        offsets,rad,labels=cfg[name]
        # No synthetic corners of the empirical set; every empirical FCL probe references its actual history row.
        probes=trace_q6((qN[active,None,:]+offsets[None,:,:]).reshape(-1,6))
        if len(probes):
            v=query_many(probes,2);dist,bd,contacts=dump_raw(out,'probe_'+name,probes,v,dict(center_time_index=np.repeat(active,len(rad)),delta_group=np.tile(np.arange(len(rad)),len(active)),delta_labels=labels,cell_radius_m=rad))
            assert bd.all(), 'joint limit violation on an explicitly checked offset'
            dist=dist.reshape(len(active),len(rad),6)
        else:dist=np.empty((0,len(rad),6));contacts=[]
        all_lower=baseline[name].copy();lim=np.zeros((len(q),6),np.int32)-1
        for ii,ig in enumerate(selected):
            l,h=startrow[ig],endrow[ig]
            centre_lower=dist[ii]-rad[:,None]*FACTOR[None,:]
            # A negative reported triangle depth is evidence of intersection. For a certificate of positive
            # separation its cell is failed and may rely only on the nominal, conservative lower bound.
            centre_lower[dist[ii]<=0]=-np.inf
            nearest=np.argmin(centre_lower,axis=0)
            robust=np.min(centre_lower,axis=0)-1e-8
            direct=robust[None,:]-(motion[l:h]+half[l:h])[:,None]*FACTOR
            better=direct>all_lower[l:h]
            lim[l:h]=np.where(better,nearest[None,:],lim[l:h])
            all_lower[l:h]=np.maximum(all_lower[l:h],direct)
        out_of_bounds=[]
        upper=cfg['joint_box'][0]
        # Direct joint limit check of all error-set extremes is exact for position limits (affine).
        names=['Joint%d'%i for i in range(1,7)]
        import xml.etree.ElementTree as ET
        from endpoint_native import URDF
        urdf=ET.parse(URDF).getroot()
        lowlim=np.array([float(urdf.find("joint[@name='%s']/limit"%k).get('lower')) for k in names])
        hilim=np.array([float(urdf.find("joint[@name='%s']/limit"%k).get('upper')) for k in names])
        with np.load(S) as zz:
            arr=zz['e6'] if name=='empirical' else zz['single'] if name=='single' else zz['corners']
            mn=arr.min(0);mx=arr.max(0)
        width=np.minimum(qN+mn-lowlim,hilim-(qN+mx)).min(axis=1)
        assert np.isfinite(width).all()
        coll=[int(i) for i,c in enumerate(contacts) if c]
        first=coll[0] if coll else None
        outcome=dict(name=name,complete_coverage=True,direct_fcl_rows=len(probes),centres_with_additional_probes=len(active),
            time_rows=len(q),original_number_of_error_members={'empirical':22835,'single':12,'corners':64,'joint_box':'continuous box'}[name],
            all_time_reference_rows_have_direct_nominal_distance=True,whole_scene_minimum_certified_positive=bool(np.min(all_lower[:,:2])>0 and np.min(width)>=0),
            minimum_bound_by_field_m=all_lower.min(0).tolist(),minimum_bound_time_indices=all_lower.argmin(0).tolist(),
            minimum_joint_bounds_headroom_rad=float(np.min(width)),collision_probe_count=len(coll),fcl_collision_witness=None)
        if first is not None:
            it,ie=divmod(first,len(rad))
            outcome['fcl_collision_witness']=dict(reference_index=int(active[it]),phase=str(phase[active[it]]),elapsed_s=float(time[active[it]]),error_id=int(labels[ie]),delta_rad=offsets[ie].tolist(),q8=probes[first].tolist(),contacts=contacts[first],interpretation='static counterfactual at a real error vector for empirical; point in set for other groups')
        per_phase={}
        for stage in np.unique(phase):
            ind=np.flatnonzero(phase==stage);quant=all_lower[ind]; ix=ind[quant.argmin(0)]; per_phase[str(stage)]=dict(minimum_bound_m=quant.min(0).tolist(),worst_index=ix.tolist(),source_stage_rows=len(ind),all_bounds_positive=bool(quant.min()>0 and width[ind].min()>=0))
        outcome['phase_result']=per_phase
        results[name]=outcome;group_min.append(all_lower)
        np.savez_compressed(out/('coverage_'+name+'.npz'),lower_m=all_lower,used_cell_for_limiting_bound=lim,mechanical_margin_rad=width)
        save(out/(name+'_receipt.json'),outcome)
    np.savez_compressed(out/'coverage_map.npz',**members,temporal_centres=grid,owner_by_2ms=owner,temporal_first=startrow,temporal_end_exclusive=endrow,extra_fcl=near,nominal_time_s=time,phase=phase,grouped_motion_to_centre_m=motion,halfstep_original_curve_m=half)
    save(out/'summary.json',dict(label=label,offlineref=ref(p/'offline_reference.npz'),direct_nominal=ref(prev/'nominal_grid.json'),error_set=ref(S),fields=FIELDS,reference_rows=len(q),temporal_cells=len(grid),refined_cells=int(sum(near)),joint_radius_m=RAD.tolist(),nominal_finger_subtree_increment_m=_radius_finger_padding,global_baseline_shift_m=naive,complete_cartesian_finite_evaluations_accounted=len(q)*22835,results=results,continuous_scope='Frozen target, fixture and nominal fingers. Constant selected error along each local continuous comparison, or arbitrary instantaneous member at every time. Position-wise containment only; does not model a dynamic physical response.',zero_integrations=0))
if __name__=='__main__':
    mode,label=sys.argv[1:3]; p=OUT/('path_'+label)
    if mode=='launch':
        grid=ROOT/'collision_analysis'/('path_grid2_'+label)
        deps=[D/'path_plan.py',D/'path_native_grid.py',D/'endpoint_native.py',DIAG/'source_snapshot/candidate_planning.py',EXE,S,p/'offline_reference.npz',p/'segments.json',grid/'nominal_each_2ms.npz',grid/'nominal_grid.json']
        launch('path_robust',label,Path(__file__).resolve(),deps)
    else:
        assert os.environ['INTEGRATED_SANDBOX']=='1';path_coverage(label,Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))

