"""Read-only archived proof replay: ROOT hashes, error-time products, old finger trace."""
from pathlib import Path
import csv
import gzip
import importlib.util
import sys
import types
import numpy as np
from identity_check import A,R,T,O,D,hashf,read,rows,save,table


def main():
    out=Path(sys.argv[1]) if len(sys.argv)>1 else D/'certificate_binding'
    out.mkdir(exist_ok=True,parents=True)
    gate=read(out/'identity.json')
    assert gate['passed']
    manifests={}
    audited={}
    def verify(p):
        p=Path(p)
        if str(p) not in audited:
            root=next(b for b in (T,R,A,O) if b in p.parents)
            if root not in manifests:
                manifests[root]={line.split('  ',1)[1]:line[:64] for line in (root/'SHA256SUMS').read_text().splitlines() if '  ' in line}
            expected=manifests[root][str(p.relative_to(root))]
            assert hashf(p)==expected,p
            audited[str(p)]=expected
        return p
    def get_rows(p):
        p=verify(p)
        opener=gzip.open if p.suffix=='.gz' else open
        with opener(p,'rt',encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
    certificate=verify(R/'source_snapshot/path_certificate.py')
    fields=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
    # The audited original arithmetic takes a path helper module. Bind its output
    # to this version and intercept source reads without copying or running the old writer.
    def fjson(p):return read(verify(p))
    def emit(name,obj):save(out/('verified_'+Path(name).name),obj)
    def emit_csv(name,obj):table(out/('verified_'+Path(name).name),obj)
    helper=types.ModuleType('path_identity')
    helper.__dict__.update(D=R,P=T,R=R.parent/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c',
        FIELDS=fields,rows=get_rows,save=emit,csvout=emit_csv,sha=hashf,index=None,jsonfile=fjson)
    sys.modules['path_identity']=helper
    # These are read directly through gzip.open/np.load in the original arithmetic.
    for b in ('error_sets/sets.npz','continuous_certificates/precision_B/signed_box/error_region_membership.jsonl.gz'):
        verify(T/b)
    spec=importlib.util.spec_from_file_location('archived_proof_arithmetic',str(certificate))
    proof=importlib.util.module_from_spec(spec);spec.loader.exec_module(proof);proof.main()
    new=read(out/'verified_certificate_readback.json')
    assert new==read(verify(R/'certificate_binding/certificate_readback.json'))
    ref=np.load(verify(T/'candidate_paths/B/trajectory.npz'),allow_pickle=False)['ref']
    f=read(verify(A/'finger_certificate/summary.json'))
    assert new['path_sha256']==f['method_ref_sha256']==gate['trajectory_sha256']
    measured=read(verify(O/'audit/init/independent_camera_settled/observed_start.json'))
    nominal=np.asarray(new['fixed_finger_pair_m'])
    deltas=np.asarray(measured['qpos'][6:8])-nominal
    assert np.array_equal(deltas*1e6,f['source_signed_offsets_um'])
    assert np.array_equal(ref[:,6:],np.tile(nominal,(len(ref),1)))
    dyn=verify(O/'raw/physics/formal_001/physics_trace.jsonl')
    n=0;errors=[];worst=[]
    with dyn.open() as stream:
        for i,line in enumerate(stream):
            import json
            rr=json.loads(line)
            assert rr['step']==i and rr['source_step']==128+i
            if not i:continue
            assert np.array_equal(nominal,rr['ctrl'][-2:])
            err=np.asarray(rr['qpos'][6:8])-nominal
            assert np.array_equal(err,np.asarray(rr['robot_qpos'][-2:])-nominal)
            errors.append(err)
    err=np.asarray(errors);outside=np.abs(err)>abs(deltas)
    mask=np.column_stack([outside,np.any(outside,axis=1)])
    per=rows(verify(A/'finger_certificate/previous_source_check.csv'))
    records=[]
    for k,name in enumerate(('left','right','either')):
        count=int(mask[:,k].sum());idx=int(np.flatnonzero(mask[:,k])[0]+1)
        assert count==int(per[k]['outside_source_abs_bound']) and idx==int(per[k]['first_old_local_step'])
        records.append(dict(which=name,old_formal_integrations=len(err),outside_source_box=count,inside=len(err)-count,first_local_step=idx,first_source_step=128+idx))
    table(out/'old_source_finger_counts.csv',records)
    assert np.array_equal(err.min(0)*1e6,f['previous_dynamic_source_finger_error_min_um']) and np.array_equal(err.max(0)*1e6,f['previous_dynamic_source_finger_error_max_um'])
    cond=get_rows(A/'finger_certificate/conditioned_bounds.csv')
    canonical=get_rows(R/'certificate_binding/six_field_bounds.csv')
    canonical={r['error_set']:r for r in canonical}
    losses=[max(abs(deltas)),max(abs(deltas)),abs(deltas[0]),abs(deltas[0]),abs(deltas[1]),abs(deltas[1])]
    verified=[]
    for r in cond:
        key=r['scope'];field=r['field']
        if key not in ('full_path','transition','unchanged'):continue
        expected=float(canonical[r['arm_error_set']][key+'_'+field+'_mm'])
        loss=losses[fields.index(field)]*1e3
        actual=float(r['transferred_lower_mm'])
        assert abs(float(r['fixed_nominal_lower_mm'])-expected)<1e-10 and abs((expected-loss)-actual)<1e-10
        verified.append((key,field,r['arm_error_set']))
    full=np.array(new['whole_signed_box_lower_mm']);small=full-np.array(losses)*1e3
    assert np.allclose(small,[f['signed_box_transferred_full_path_mm'][k] for k in fields],rtol=0,atol=1e-10)
    paired=read(verify(A/'finger_certificate/paired_sample_receipt.json'))
    pairs=get_rows(A/'finger_certificate/paired_distance_changes.csv')
    assert len(pairs)==paired['paired_states']*len(fields) and paired['new_static_fcl_states']==2*paired['paired_states']
    endpoints=gate['endpoint_records']; save(out/'coverage.json',{
        'P6':'PARTIAL','archived_fixed_finger_path_binding':'PASS','small_finger_domain_transfer':'PASS_CONDITIONAL',
        'independent_actual_method_B_full_dynamic_finger_evidence':'UNAVAILABLE','method_B_execution_permission':False,
        'proof_recomputed_matches_archived_receipt_all_fields':True,'certificate_scope':'stationary frozen world/carton, signed 6-arm angular error box, fixed finger reference, continuous path progress',
        'physical_error_source_groups':1,'raw_trace_exceedances':records,'old_finger_measured_error_min_um':(err.min(0)*1e6).tolist(),
        'old_finger_measured_error_max_um':(err.max(0)*1e6).tolist(),'actual_finger_error_um_at_source128':(deltas*1e6).tolist(),'small_box_m':f['conditional_box_m'],
        'method_B_full_observed_finger_rows':f['verified_full_method_B_dynamic_finger_samples'],'verified_archived_conditioned_rows':len(verified),
        'fixed_finger_box_mm':dict(zip(fields,full.tolist())),'conditioned_box_mm':dict(zip(fields,small.tolist())),
        'historical_static_fcl_states':paired['new_static_fcl_states'],'historical_static_paired_states':paired['paired_states'],
        'historical_sampled_forbidden':paired['sampled_disallowed_collisions'],'historical_static_bound_excess':paired['bound_excesses'],
        'mechanical_limit_only_world_bound_mm':f['mechanical_domain_world_bound_mm'],'mechanical_limit_only_does_not_imply_observed_collision':True,
        'space_time_partition':new['audit_mass_by_leg'],'box_tree_nodes':new['signed_box_tree_nodes'],'positive_unresolved_cells':new['positive_unresolved_cells'],
        'precision_unmet_cells':new['optional_target_unmet_cells'],'optional_target_mm':new['optional_target_mm'],
        'verified_reference_endpoints':endpoints,'actual_fcl_calls':0,'actual_mujoco_calls':0,'physical_steps':0,'motion_permission':False})
    table(out/'proof_sources.csv',[dict(path=p,sha256=h) for p,h in audited.items()])
    print(records);print('conditional rows',len(verified),'fixed and conditional LB',full,small)


if __name__=='__main__':main()
