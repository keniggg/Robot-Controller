"""Reconstruct every inherited world/self time-cell bound, including union of signed error boxes."""
from research_io import *
import numpy as np

def main():
    root=R/'collision_analysis/path_robust_SMALL_CORRECTION'
    meta=read(root/'summary.json')
    with np.load(R/'plans/path_SMALL_CORRECTION/offline_reference.npz') as f:q=f['q8'];t=f['time_s'];phase=f['phase']
    with np.load(R/'error_sets/sets.npz') as f:e=f['e6'];single=f['single'];corner=f['corners'];lo=f['lo'];hi=f['hi']
    with np.load(R/'collision_analysis/path_grid2_SMALL_CORRECTION/nominal_each_2ms.npz') as f:nom=f['distance_m']
    rad=np.asarray(meta['joint_radius_m']);fac=np.array([1,2,1,1,1,1]);eps=1e-8
    c=np.load(root/'coverage_map.npz')
    a,b=c['cell_low'],c['cell_high'];assert np.all(a>=lo) and np.all(b<=hi) and np.all(b>a)
    for i in range(len(a)):
        for j in range(i):assert not np.all(np.minimum(b[i],b[j])>np.maximum(a[i],a[j]))
    assert abs(np.prod((b-a)/(hi-lo),axis=1).sum()-1.)<1e-12
    centres=c['temporal_centres'];owners=c['owner_by_2ms']
    assert np.array_equal(c['temporal_first'][1:],c['temporal_end_exclusive'][:-1])
    assert c['temporal_first'][0]==0 and c['temporal_end_exclusive'][-1]==len(q)
    move=np.abs(q[:,:6]-q[centres[owners],:6])@rad
    assert np.max(abs(move-c['grouped_motion_to_centre_m']))<1e-13
    pdir=R/'plans/path_SMALL_CORRECTION'
    segments=read(pdir/'segments.json'); half=np.zeros(len(q))
    for s in segments:
        i=s['begin_index'];k=s['count'];dr=np.abs(np.subtract(s['to_q'],s['from_q']))
        v=1.875*dr/s['T'];assert np.allclose(v,s['vmax'])
        idx=slice(max(0,i-1),min(i+k+1,len(q)));half[idx]=np.maximum(half[idx],rad@v*.001)
    assert np.max(np.abs(half-c['halfstep_original_curve_m']))<1e-13
    keep=phase!='move_B';assert np.array_equal(np.flatnonzero(~keep),np.arange(31681,36091))
    idx=np.flatnonzero(keep);blocks=np.where(idx<31681,'unchanged_prefix','unchanged_B_hold')
    sources=[];groups={}
    for name,off in [('joint_box',(a+b)/2),('corners',corner),('single',single),('empirical',e[c['cluster_center_rows']])]:
        with np.load(root/('probe_'+name+'.npz')) as p:
            arr=p['distance_m'].reshape(-1,len(off),6); qi=p['center_time_index'].reshape(-1,len(off))[:,0]
            radius=p['cell_radius_m'];assert np.all(p['joint_bounds'])
            actual=p['q8'].reshape(-1,len(off),8)
            assert np.allclose(actual[:,:,:6],q[qi,None,:6]+off[None,:,:],rtol=0,atol=2e-15)
        if name=='joint_box':assert np.allclose(radius,((b-a)/2)@rad,rtol=0,atol=1e-14)
        if name=='empirical':
            membership=c['empirical_error_to_cluster'];assert np.max(np.abs(e-off[membership])@rad-radius[membership])<1e-13
        if name in ('corners','single'):assert np.all(radius==0)
        alloff=e if name=='empirical' else single if name=='single' else corner
        naive=np.max(np.abs(alloff)@rad)
        result=nom-(naive+half[:,None])*fac-eps
        assert np.array_equal(centres[c['extra_fcl']],qi)
        for n,tid in enumerate(np.flatnonzero(c['extra_fcl'])):
            l=c['temporal_first'][tid];h=c['temporal_end_exclusive'][tid]
            prob=np.where(arr[n]>0,arr[n]-radius[:,None]*fac,-np.inf).min(axis=0)
            result[l:h]=np.maximum(result[l:h],prob-(move[l:h]+half[l:h])[:,None]*fac-eps)
        with np.load(root/('coverage_'+name+'.npz')) as f:err=np.max(np.abs(result-f['lower_m']))
        assert err<2e-13 and np.all(result[keep]>0),(name,err)
        groups[name]=result[idx]
        sources.append({'set':name,'max_readback_difference_m':float(err),'rows':int(keep.sum()),'component_min_m':result[keep].min(axis=0).tolist(),'observed_mechanical_clearance':False})
    np.savez_compressed(D/'continuous_certificates/common_bounds.npz',source_index=idx,parent_time=t[idx],phase=phase[idx],region=blocks,nominal=nom[idx],nominal_continuous=nom[idx]-half[idx,None]*fac-eps,**groups)
    write(D/'continuous_certificates/common_check.json',dict(parent=str(R),numerical_reserve_m=eps,radii_m=rad.tolist(),axis_order=meta['fields'],prefix_end_and_new_move_start_s=63.362,source_moveB_span_indices=[31681,36090],B_hold_includes_final_row=True,disjoint_error_cells=len(a),undecided_common_time_slices=0,halfstep_direction='both directions to nearest sample within unchanged trajectory; boundary hold remains constant to new A-to-B start and B final state',errors=sources))
    print([(x['set'],x['component_min_m'][0]) for x in sources])
if __name__=='__main__':main()
