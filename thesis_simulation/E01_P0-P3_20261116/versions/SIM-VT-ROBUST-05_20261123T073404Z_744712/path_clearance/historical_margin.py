"""Pointwise gap bounds for frozen Method B and synchronous eight-channel historical errors.
No dynamics, interpolation, resampling of errors, planner, controller or MuJoCo calls.
"""
import csv,hashlib,sys,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from native_readback import D,P,V,R,T,A,SEG,FIELDS,checked,read,sha,save,table

M=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
INPUTS={}
def archive(root,name):
    p=checked(root,name)
    INPUTS[str(p)]=sha(p)
    return p
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def arrhash(a):
    return hashlib.sha256(np.ascontiguousarray(a,dtype='<f8').tobytes()).hexdigest()
def spans(n,first,last,mode):
    if mode=='source_clock':
        k=np.arange(first+1,min(last,n)+1)
        return k,k-1
    m=min(n,last-first)
    if mode=='restart':return first+np.arange(1,m+1),np.arange(m)
    if mode=='align_end':return last+np.arange(-m+1,1),np.arange(n-m,n)
    raise ValueError(mode)
def bounds(fingers,r):
    h=np.abs(fingers)
    max_f=h.max(axis=1)
    return (r[:,None]*[1,2,1,1,1,1] + np.column_stack((max_f,max_f,h[:,0],h[:,0],h[:,1],h[:,1])))
def prepare():
    input_path=archive(T,'candidate_paths/B/trajectory.npz')
    traj=np.load(input_path);ref=traj['ref']; t=traj['t_s']; v=traj['v_ref']; acc=traj['a_ref']; j=traj['jerk_ref']
    reg=np.load(P/'native_registered/actual_fcl.npz')
    assert read(P/'native_registered/isolation_result.json')['passed']
    reg_nom=reg['stage']=='nominal'
    inherited=np.load(archive(R,'collision_analysis/path_grid2_SMALL_CORRECTION/nominal_each_2ms.npz'))
    old_ref=np.load(archive(R,'plans/path_SMALL_CORRECTION/offline_reference.npz'))['q8']
    assert np.array_equal(inherited['fields'],FIELDS) and np.array_equal(reg['field_names'],FIELDS)
    assert np.array_equal(ref[:31681],old_ref[:31681]) and np.array_equal(ref[36950:],old_ref[-667:])
    assert np.array_equal(reg['row'][reg_nom],np.arange(31681,36950)) and np.array_equal(reg['q8'][reg_nom],ref[31681:36950])
    nominal=np.vstack((inherited['distance_m'][:31681],reg['distances_m'][reg_nom],inherited['distance_m'][-667:]))
    assert len(nominal)==37617 and np.all(nominal>0)
    model=archive(M,'models/research/observed_state_measured_camera_collision.urdf')
    urdf=ET.parse(model);names=['Joint'+str(i) for i in range(1,7)]+['left_finger','right_finger']
    joint_limits=np.array([[float(urdf.find("joint[@name='%s']/limit"%k).get(attr)) for attr in ('lower','upper')] for k in names])
    source=read(archive(T,'continuous_certificates/common_check.json'));rad=np.array(source['radii_m']);reserve=source['numerical_reserve_m']
    certified=read(archive(A,'certificate_binding/coverage.json'))
    archive(A,'finger_comparison/sensitivity_geometry.py')
    # Same full-path lower bound at every progress value (conservative).
    full_lower=np.array([certified['fixed_finger_box_mm'][f]*.001 for f in FIELDS])
    frozen=np.load(archive(R,'error_sets/sets.npz'))
    lower,upper=frozen['lo'],frozen['hi']
    summary=[];stations=[];catalog=[];witness_ids={};target_cases=[];saved={}
    for seg,(i,k) in SEG.items():
        ids=slice(i,k+1)
        record=dict(segment=seg,first=i,last=k,first_s=float(t[i]),last_s=float(t[k]),dt_s=.002,n_unique_segment_nodes=k-i+1,intervals=k-i,
          sha256_full_file=sha(input_path),sha256_q8_LE_f64_rows=arrhash(ref[ids]),sha256_time_reference_v_a_jerk_LE_f64=arrhash(np.column_stack((t[ids],ref[ids],v[ids],acc[ids],j[ids]))),
          start_q8=ref[i].tolist(),end_q8=ref[k].tolist(),min_q8=np.min(ref[ids],axis=0).tolist(),max_q8=np.max(ref[ids],axis=0).tolist(),
          velocity_abs_max=np.max(abs(v[ids]),axis=0).tolist(),accel_abs_max=np.max(abs(acc[ids]),axis=0).tolist(),jerk_abs_max=np.max(abs(j[ids]),axis=0).tolist(),
          coordinate_units=['rad']*6+['m']*2,observed_reference_only=True,confirmed_braking_distance=None,approved_dynamic_motion=False)
        stations.append(record)
        for col,f in enumerate(FIELDS):
            loc=i+nominal[ids,col].argmin()
            summary.append(dict(segment=seg,field=f,minimum_nominal_grid_mm=nominal[loc,col]*1000,row=int(loc),elapsed_s=float(t[loc]),node_count=k-i+1))
    save(D/'segment_protocols/frozen_segment_parameters.json',stations)
    table(P/'nominal_segment_minima.csv',summary)
    np.savez_compressed(P/'nominal_all_nodes.npz',path_row=np.arange(len(ref)),distance_m=nominal,fields=np.array(FIELDS),time_s=t)
    for src in sorted((D/'raw_index').glob('*.npz')):
        tag=src.stem
        meta=read(src.with_suffix('.json'))
        assert sha(src)==meta['raw_sha256']
        INPUTS[str(src)]=meta['raw_sha256']
        z=np.load(src);e=z['e8'];step=z['local_step']
        assert np.array_equal(e,z['q_actual']-z['ctrl']) and np.isfinite(e).all()
        assert np.array_equal(step,np.arange(1,len(e)+1)) and z['validity'].all()
        n=len(e);valid_rows=np.zeros(n,dtype=bool)
        for seg,(i,k) in SEG.items():
            for mode in ('source_clock','restart','align_end'):
                idx,h=spans(n,i,k,mode)
                if len(h)==0:continue
                valid_rows[h]=True
                d=e[h];r_all=np.abs(d[:,:6])@rad
                excess=np.abs(d[:,:6]-np.clip(d[:,:6],lower,upper))
                r_out=excess@rad
                dq8=ref[idx]+d
                geometric_valid=np.all((dq8>=joint_limits[:,0])&(dq8<=joint_limits[:,1]),axis=1)
                assert geometric_valid.all(),tag
                key=tag+'_'+seg+'_'+mode
                both=[]
                for arm_only in (True,False):
                    fingers=np.zeros_like(d[:,6:]) if arm_only else d[:,6:]
                    off=bounds(fingers,r_all);outside=bounds(fingers,r_out)
                    lower_grid=np.maximum(nominal[idx]-off,full_lower-outside)-reserve
                    both.append(lower_grid)
                    variant='arm_only' if arm_only else 'arm_and_fingers'
                    label_indices=set()
                    for field,f in enumerate(FIELDS):
                        m=int(np.argmin(lower_grid[:,field]));label_indices.add(m)
                        # Also sample each sixteenth of the course at its weakest world clearance.
                    for block in np.array_split(np.arange(len(h)),min(16,len(h))):
                        label_indices.add(int(block[np.argmin(lower_grid[block,0])]))
                    label_indices.update((0,len(h)-1,int(np.argmax(fingers.max(axis=1))),int(np.argmax(np.max(np.abs(fingers),axis=1)))))
                    for ix in sorted(label_indices):
                        q=dq8[ix].copy()
                        if arm_only:q[6:]=ref[idx[ix],6:]
                        key_q=q.tobytes()
                        if key_q not in witness_ids:witness_ids[key_q]=len(witness_ids)
                        target_cases.append(dict(q_index=witness_ids[key_q],stream=tag,physical_group=meta['group'],mapping=mode,segment=seg,variant=variant,path_row=int(idx[ix]),
                          historical_local_step=int(step[h[ix]]),historical_source_step=int(z['source_step'][h[ix]]),lower_world_m=float(lower_grid[ix,0]),lower_self_m=float(lower_grid[ix,1])))
                # All other fields are reproducible directly from the six nominal fields and the source e8 vectors.
                saved[key]=np.column_stack((idx,h+1,both[0].min(axis=1),both[1].min(axis=1)))
                for col,f in enumerate(FIELDS):
                    lowrow=int(np.argmin(both[1][:,col]))
                    catalog.append(dict(stream=tag,physical_group=meta['group'],mapping=mode,segment=seg,field=f,
                      point_count=len(h),outside_frozen_6axis_box=int(np.sum(r_out>0)),max_finger_error_um=float(np.max(np.abs(d[:,6:]))*1e6),
                      lower_arm_only_mm=float(np.min(both[0][:,col])*1000),lower_arm_and_fingers_mm=float(both[1][lowrow,col]*1000),
                      row_of_lower=int(idx[lowrow]),historical_step_of_lower=int(step[h[lowrow]]),nonpositive_bounds=int(np.sum(both[1][:,col]<=0)),limits_violations=int(np.sum(~geometric_valid))))
        assert np.all(valid_rows),str((tag,np.count_nonzero(~valid_rows)))
    table(P/'all_stream_bounds.csv',catalog);table(P/'multisource_witness_index.csv',target_cases)
    np.savez_compressed(P/'stepwise_transfer.npz',**saved)
    study_inputs=P/'static_multisource_inputs.npz'
    nq=len(witness_ids);q8=np.array([np.frombuffer(k,dtype=np.float64) for k in witness_ids])
    np.savez_compressed(study_inputs,q8=q8,stage=np.full(nq,'multistream'),variant=np.full(nq,'paired_by_witness_id'),row=np.arange(nq),old_formal_local_step=np.full(nq,-1))
    roster=dict(read(P/'static_registered_roster.json')['canonical_source_sha256'])
    roster.update({str(study_inputs):sha(study_inputs),str(Path(__file__).resolve()):sha(Path(__file__).resolve())})
    save(P/'static_multisource_roster.json',{'canonical_source_sha256':roster})
    save(P/'margin_sources.json',{'verified':INPUTS,'registered_native_npz':sha(P/'native_registered/actual_fcl.npz'),'frozen_fields':FIELDS,'signed_arm_box':{'min':lower.tolist(),'max':upper.tolist()},
      'pair_displacement_multiplier':[1,2,1,1,1,1],'arm_lever_m':rad.tolist(),'reserve_m':reserve,'active_self_excludes_finger_pair':True,
      'distinct_static_witness_inputs':nq,'witness_alias_rows':len(target_cases),'stream_mappings':len(saved),
      'stepwise_array_columns':['method_B_row','historical_local_step','min_six_fields_arm_only_lower_m','min_six_fields_with_fingers_lower_m']})
    print('multisource static states',nq,'associations',len(target_cases),'mapped rows',sum(len(a) for a in saved.values()),flush=True)
if __name__=='__main__': prepare()
