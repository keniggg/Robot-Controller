"""Recompute the archived certificate bounds numerically. No native query or control interface."""
import gzip, json
from pathlib import Path
import numpy as np
from path_identity import D,P,R,FIELDS,rows,save,csvout,sha,index,jsonfile

def token(r):return int(r['leg']),float(r['v_lo']),float(r['v_hi']),int(r['error_cell'])
def main():
    roster=jsonfile(P/'configs/cert_roster_precision_B.json')['canonical_source_sha256'];ids=[]
    for name,ident in roster.items():
        f=Path(name);actual=sha(f);ids.append(dict(path=name,expected=ident,actual=actual,match=actual==ident))
    csvout('certificate_binding/source_roster_readback.csv',ids)
    assert all(i['match'] for i in ids)
    model_id=next(i['actual'] for i in ids if i['path'].endswith('/model.xml'))
    identity=jsonfile(D/'path_binding/path_identity.json');assert identity['source_model_sha256']==model_id
    legs=jsonfile(P/'candidate_paths/legs.json')['candidates']['B']
    final=jsonfile(P/'continuous_certificates/final_path_binding.json')['methods']['B']
    for k in ('trajectory','geometry','final_manifest'):
        assert final[k]['sha256']==sha(Path(final[k]['path']))
    radii=np.array(jsonfile(P/'continuous_certificates/common_check.json')['radii_m'])
    err=np.load(P/'error_sets/sets.npz')
    elo,ehi=err['lo'],err['hi'];assert np.array_equal(err['e6'].min(0),elo) and np.array_equal(err['e6'].max(0),ehi)
    assert err['e6'].shape==(22835,6) and err['corners'].shape==(64,6) and err['single'].shape==(12,6)
    folder=P/'continuous_certificates/precision_B/signed_box'
    with gzip.open(folder/'error_region_membership.jsonl.gz','rt') as h:cells=[json.loads(l) for l in h]
    assert np.array_equal(cells[0]['lo'],elo) and np.array_equal(cells[0]['hi'],ehi)
    # Verify each split forms an exact partition of its parent box.
    for i,c in enumerate(cells):
        lo,hi=np.array(c['lo']),np.array(c['hi']);assert i==c['id'] and np.array_equal(.5*(lo+hi),c['center'])
        assert abs(np.dot(radii,.5*(hi-lo))-c['rad'])<1e-15
        kids=c.get('children')
        if kids:
            l,r=(cells[k] for k in kids); lhi=np.array(l['hi']);rlo=np.array(r['lo'])
            axis=np.flatnonzero(lhi!=hi)
            assert len(axis)==1 and np.array_equal(l['lo'],lo) and np.array_equal(r['hi'],hi)
            ax=int(axis[0]);assert np.array_equal(np.delete(lhi,ax),np.delete(hi,ax))
            assert np.array_equal(np.delete(rlo,ax),np.delete(lo,ax)) and lhi[ax]==rlo[ax]
            assert lo[ax]<rlo[ax]<hi[ax] and l['mass']+r['mass']==c['mass']
    coarse=jsonfile(P/'continuous_certificates/continuous_B/signed_box/result.json')
    refined=jsonfile(folder/'result.json');front=jsonfile(P/'collision_analysis/precision_frontier_B.json')
    way=np.array(legs['waypoints_q8'])[:,:6];segR=np.abs(np.diff(way,axis=0))@radii
    one_ms=segR*1.875/np.asarray(final['final_durations_s'])*.001
    assert np.allclose(one_ms, refined['sampling_plus_time_half_allowance_m'],atol=1e-16,rtol=0)
    assert np.all(np.asarray(coarse['sampling_plus_time_half_allowance_m'])+1e-16>=one_ms)
    reserve=refined['numerical_reserve_m']; mult=np.array([1,2,1,1,1,1])
    covered=rows(folder/'positive_leaves.csv.gz');pending=rows(folder/'unresolved.csv.gz')
    transferred=rows(P/'collision_analysis/precision_frontier_B.csv.gz')
    assert {token(x) for x in pending}=={token(x) for x in transferred} and len(pending)==len(transferred)==19200
    assert len(set(token(x) for x in covered+pending))==len(covered)+len(pending)
    minimum=np.full(6,np.inf);direct_err=0.;seed_err=0.;mass=[0.,0.]
    leaves_by_leg=[{},{}]
    for rr in covered+transferred:
        leg,v0,v1,cell_id=token(rr)
        mass[leg]+=(v1-v0)*cells[cell_id]['mass']
        leaves_by_leg[leg].setdefault(cell_id,[]).append((v0,v1))
        if 'observed_world' in rr:
            assert abs(float(rr['fraction_error_set'])-cells[cell_id]['mass'])<1e-14
            arc,rad,one=float(rr['path_half_arc_m']),float(rr['error_radius_m']),float(rr['one_ms_extra_m'])
            obs=np.array([float(rr['observed_'+k]) for k in FIELDS]);lb=np.array([float(rr['lower_'+k]) for k in FIELDS])
            raw=obs-(arc+rad+one)*mult-reserve
            direct_err=max(direct_err,float(np.max(np.abs(raw-lb))))
            assert np.max(np.abs(raw-lb))<1e-12
        else:
            arc,rad,one=float(rr['path_half_m']),float(rr['err_half_m']),float(rr['extra_1ms_m'])
            seed=float(rr['world_seed_dist_m']);travel=float(rr['distance_to_seed_bound_m'])
            raw=seed-(travel+rad+arc+one)-reserve
            diff=abs(raw-float(rr['raw_nearby_lower_world_m']));seed_err=max(seed_err,diff)
            assert diff<1e-12 and rr['covered_without_new_fcl']=='True'
            lb=np.array([float(rr['final_'+k+'_m']) for k in FIELDS])
            assert abs(lb[0]-float(rr['applied_lower_world_m']))<1e-12
        assert abs(arc-segR[leg]*(v1-v0)/2)<1e-15 and abs(rad-cells[cell_id]['rad'])<1e-15
        assert abs(one-one_ms[leg])<1e-16 and min(lb)>0
        minimum=np.minimum(minimum,lb)
    # Check geometric support for each terminal error cell. Path segments recorded on the
    # ancestral route must partition [0,1] without missing or double-counted intervals.
    for leg,bucket in enumerate(leaves_by_leg):
        stack=[(0,())]
        while stack:
            cid,inherited=stack.pop(); spans=inherited+tuple(bucket.get(cid,[]));kids=cells[cid].get('children')
            if kids:
                stack.extend((c,spans) for c in kids)
            else:
                ordered=sorted(spans);assert ordered and ordered[0][0]==0 and ordered[-1][1]==1
                assert all(a[1]==b[0] for a,b in zip(ordered,ordered[1:]))
    assert np.allclose(mass,[1.,1.],atol=1e-15,rtol=0)
    assert np.allclose(minimum,front['lower_m'],atol=1e-14,rtol=0)
    decision=jsonfile(P/'results/decision.json')['methods']['B']
    summary_rows=[x for x in rows(P/'results/full_bounds_by_set.csv') if x['method']=='B']
    keep=[]
    for s in summary_rows:
        left=np.array([float(s['unchanged_'+f+'_mm']) for f in FIELDS])
        right=np.array([float(s['transition_'+f+'_mm']) for f in FIELDS])
        full=np.array([float(s['full_path_'+f+'_mm']) for f in FIELDS])
        assert np.array_equal(np.minimum(left,right),full)
        assert np.allclose(full,decision['complete_lower_fields_mm'][s['error_set']],atol=1e-12,rtol=0)
        if s['error_set']=='signed_box': assert np.allclose(right,minimum*1000,atol=1e-12,rtol=0)
        keep.append(s)
    csvout('certificate_binding/six_field_bounds.csv',keep)
    assert len(keep)==6
    out=dict(status='PASS_ARCHIVED_CERTIFICATE_BINDING_FIXED_FINGERS',path_sha256=identity['path_sha256'],model_sha256=model_id,scene_roster_count=len(roster),sha256sums_of_robust02=identity['parent_sha256sums'],source_measured_arm_error_sign='q_actual - q_reference',observed_physical_groups=1,empirical_rows=len(err['e6']),single_axes=len(err['single']),corners=len(err['corners']),signed_box_lower_rad=elo.tolist(),signed_box_upper_rad=ehi.tolist(),fixed_finger_pair_m=final['all_final_fingers_exact_m'],covers_general_finger_offsets=False,base_proof_queries_reexecuted=0,signed_box_tree_nodes=len(cells),checked_two_legs_space_time_partition=True,audit_mass_by_leg=mass,numerical_reserve_m=reserve,radius_m_per_rad=radii.tolist(),leg_final_one_ms_additive_m=one_ms.tolist(),leg_preliminary_one_ms_additive_m=coarse['sampling_plus_time_half_allowance_m'],self_pair_halfstep_multiplier=2,preliminary_complete_leaves=coarse['certified_leaves'],preliminary_positive_unresolved=coarse['unresolved_leaves'],precision_direct_leaves=len(covered),precision_frontier_cells=len(transferred),optional_target_mm=front['target_m']*1000,optional_target_unmet_cells=front['cells_below_precision_target'],positive_unresolved_cells=0,per_cell_direct_lower_formula_max_abs_m=direct_err,per_cell_frontier_transfer_formula_max_abs_m=seed_err,field_order=FIELDS,transfer_signed_box_lower_mm=(minimum*1000).tolist(),whole_signed_box_lower_mm=decision['complete_lower_fields_mm']['signed_box'],other_link_environment_lower_mm=decision['other_link_environment_all_sets_lower_mm'],weakest_separate_bounds_mm=1000*decision['weakest_separate_set_lower_m'],new_fcl=0,new_steps=0,new_trajectory_created=False,scope='archived continuously interpolated q6 plus frozen signed error box at fixed nominal slides; no transfer to arbitrary independent measured finger states, dynamics or current motion authorization')
    save('certificate_binding/certificate_readback.json',out)

if __name__=='__main__':main()
