"""Reconcile archived state, enum layout and formal trace, without loading any physics engine."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def read_csv(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def read_json(path):
    return json.loads(path.read_text())


def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def bits(x):
    return np.asarray(x, dtype='<f8').view('<u8')


def equal(x, y):
    return np.array_equal(bits(x), bits(y))


def outline(r):
    keep = ('run_id','source_group_id','model_sha256','step','source_step','simulated_seconds',
            'monotonic_ns','phase','ctrl_writer_calls','ctrl_value_change_calls','applied_reference_index',
            'qpos','qvel','ctrl','robot_qpos','robot_qvel','actuator_position_reference','actuator_force',
            'target_pos_m','target_quaternion_wxyz','target_linear_velocity_m_s','target_angular_velocity_rad_s',
            'active_support','support_force_up_n','support_penetration_m','constraint_count',
            'all_pairs','support_contacts','warning_counts','actual_robot_target_contact','guard_failure','opening_m')
    return {k: r.get(k) for k in keep}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    here=Path(__file__).resolve().parent
    parser.add_argument('--versions', type=Path, default=here.parents[1])
    parser.add_argument('--output', type=Path, default=here)
    args=parser.parse_args()
    v=args.versions
    out=args.output
    out.mkdir(parents=True,exist_ok=True)
    rob=v/'SIM-VT-ROBUST-03_20261123T054621Z_30d457'
    obs=v/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
    reapp=v/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
    reuse=v/'SIM-REUSE-01_20261119T012026Z_3b8ebc'
    runtime='source_snapshot/.worktrees/protocol-v3-upgrade/.runtime/mujoco-3.2.3/mujoco/'
    rs=rob/'restored_state'
    sett=obs/'raw/independent_settled'
    formal=obs/'raw/physics/formal_001'
    paths={
        rob: [rs/name for name in ('vectors.npz','state_layout.csv','state_components.csv','recovery_receipt.json','contact_comparison.json','reference_chain.json')]+[rob/'source_snapshot/restore_readonly.py'],
        obs: [sett/name for name in ('physically_settled_initial_state.json','trajectory.jsonl','settling_result.json','imports.3.json')]+
             [formal/name for name in ('physics_trace.jsonl','restore_verification.json','trial_receipt.json','imports.3.json')]+
             [obs/'source_snapshot/obspose_worker.py',obs/'audit/init/independent_camera_settled/observed_start.json',obs/'source/independent_init_worktree/simulation_validation/research_carton_settling.py'],
        reapp:[reapp/'models/frozen_scene/model.xml',reapp/'source/worktree/simulation_validation/research_carton_settling.py'],
        reuse:[reuse/(runtime+tail) for tail in ('include/mujoco/mjdata.h','include/mujoco/mjtnum.h','include/mujoco/mujoco.h','__init__.py')]}
    hashed=[]
    for root, files in paths.items():
        manifest=root/'SHA256SUMS'
        refs=dict((line.split('  ',1)[1],line[:64]) for line in manifest.read_text().splitlines() if '  ' in line)
        mhash=digest(manifest)
        for p in files:
            exp=refs[str(p.relative_to(root))]
            got=digest(p)
            assert got==exp,(p,exp,got)
            hashed.append(dict(path=str(p),bytes=p.stat().st_size,sha256=got,manifest=str(manifest),manifest_sha256=mhash,match=True))
    write_csv(out/'sources.csv',hashed)
    assert '#define mjVERSION_HEADER 323' in (reuse/(runtime+'include/mujoco/mujoco.h')).read_text()
    header=(reuse/(runtime+'include/mujoco/mjdata.h')).read_text()
    types=(reuse/(runtime+'include/mujoco/mjtnum.h')).read_text()
    assert 'typedef double mjtNum' in types and 'typedef unsigned char mjtByte' in types
    for folder, actual_measure in ((sett,paths[obs][-1]),(formal,paths[reapp][1])):
        imports={one['path']:one['sha256'] for one in read_json(folder/'imports.3.json')['sources'] if 'path' in one}
        for file in (actual_measure,paths[reuse][-1]):
            assert imports[str(file)]==digest(file)
    model=ET.parse(paths[reapp][0]).getroot()
    wb=model.find('worldbody')
    body=['world']+[b.get('name') for b in wb.iter('body')]
    joint=[j.get('name') for j in wb.iter('joint')]
    actuators=[a.get('name') for a in model.find('actuator')]
    assert [a.get('joint') for a in model.find('actuator')]==joint and len(actuators)==8 and len(body)==12
    eq=model.find('equality')[0].get('name')
    mocap=[b.get('name') for b in wb.iter('body') if b.get('mocap')=='true'][0]
    carton=next(wb.iter('freejoint')).get('name')
    pos=joint+[carton+'.'+part for part in ('x','y','z','qw','qx','qy','qz')]
    tangent=joint+[carton+'.'+part for part in ('vx','vy','vz','wx','wy','wz')]
    spec={
      'TIME':('time','physical time',['time'],['s']),
      'QPOS':('qpos','generalized configuration',pos,['rad']*6+['m']*5+['1']*4),
      'QVEL':('qvel','generalized velocity',tangent,['rad/s']*6+['m/s']*5+['rad/s']*3),
      'ACT':('act','actuator activation',[],[]),
      'WARMSTART':('qacc_warmstart','solver history',tangent,['rad/s²']*6+['m/s²']*5+['rad/s²']*3),
      'CTRL':('ctrl','native control input',actuators,['rad']*6+['m']*2),
      'QFRC_APPLIED':('qfrc_applied','user-applied generalized force',tangent,['N·m']*6+['N']*5+['N·m']*3),
      'XFRC_APPLIED':('xfrc_applied','user-applied Cartesian wrench',[b+'.'+a for b in body for a in ('fx','fy','fz','tx','ty','tz')],(['N']*3+['N·m']*3)*len(body)),
      'EQ_ACTIVE':('eq_active','constraint enable',[eq],['0/1']),
      'MOCAP_POS':('mocap_pos','kinematic environment input',[mocap+'.'+a for a in 'xyz'],['m']*3),
      'MOCAP_QUAT':('mocap_quat','kinematic environment input',[mocap+'.'+a for a in ('qw','qx','qy','qz')],['1']*4),
      'USERDATA':('userdata','user data',[],[]),'PLUGIN':('plugin_state','plugin internal state',[],[])}
    receipt=read_json(rs/'recovery_receipt.json')
    state=read_json(sett/'physically_settled_initial_state.json')
    observed=read_json(obs/'audit/init/independent_camera_settled/observed_start.json')
    restore=read_json(formal/'restore_verification.json')
    arc=read_json(rs/'contact_comparison.json')
    receipt2=read_json(formal/'trial_receipt.json')
    names=['source','fresh','masked_import','after_forward']
    with np.load(rs/'vectors.npz',allow_pickle=False) as n:
        assert set(names)==set(n.files)
        a={k:n[k] for k in names}
    assert all(x.shape==(146,) and x.dtype.str=='<f8' and np.isfinite(x).all() for x in a.values())
    source=a['source']
    vector_hashes={k:hashlib.sha256(x.tobytes()).hexdigest() for k,x in a.items()}
    assert vector_hashes['source']==observed['integration_f64le_sha256']==receipt['sealed_integration_sha256']
    assert vector_hashes['masked_import']==receipt['imported_integration_sha256'] and vector_hashes['after_forward']==receipt['after_forward_integration_sha256']
    assert equal(state['state'],source) and equal(observed['state'],source)
    assert observed['state_spec']==state['state_spec']==receipt['state_spec']==8191 and receipt['imported_spec']==8159
    assert receipt['sealed_restore_receipt']==restore
    table=read_csv(rs/'state_components.csv')
    layout=read_csv(rs/'state_layout.csv')
    assert len(table)==146 and len(layout)==13
    groups=[]; rows=[]
    for g in layout:
        field=g['field']
        member,kind,labels,units=spec[field[len('mjSTATE_'):]]
        offset=int(g['offset']); size=int(g['size']); bit=int(g['bit'])
        native='mjtByte (uint8)' if member=='eq_active' else 'mjtNum (float64)'
        assert size==len(labels)==len(units) and offset==len(rows) and (member+';') in header
        subset=slice(offset,offset+size)
        group=dict(field=field,native_member='mjData.'+member,bit=bit,packed_start=offset,length=size,
            packed_end_inclusive=offset+size-1 if size else '',native_dtype=native,packed_dtype='<f8',classification=kind,
            masked_import_requests_field=bool(bit&receipt['imported_spec']))
        for name in ('fresh','masked_import','after_forward'):
            group['bitwise_different_'+name]=int(np.count_nonzero(bits(a[name][subset])!=bits(source[subset])))
        assert group['bitwise_different_masked_import']==int(g['before_forward_mismatches']) and group['bitwise_different_after_forward']==int(g['after_forward_mismatches'])
        groups.append(group)
        for idx,(label,unit) in enumerate(zip(labels,units),offset):
            row=table[idx];sub=idx-offset
            assert int(row['index'])==idx and int(row['index_in_field'])==sub and row['field']==field
            for name,key in zip(names,('sealed','fresh','masked_import','after_forward')):
                assert equal(float(row[key]),a[name][idx])
            assert (row['import_exact']=='True')==equal(a['masked_import'][idx],source[idx])
            assert (row['after_forward_exact']=='True')==equal(a['after_forward'][idx],source[idx])
            one=dict(packed_index=idx,field=field,native_member=member,native_index=sub,native_component=label,
                     classification=kind,unit=unit,packed_dtype='<f8',native_dtype=native)
            for name in names:
                one[name]=repr(float(a[name][idx]))
                one[name+'_u64hex']=format(int(bits(a[name][idx])),'016x')
                one[name+'_equals_source']=equal(a[name][idx],source[idx])
            rows.append(one)
    write_csv(out/'state_fields.csv',groups);write_csv(out/'146_components.csv',rows)
    assert receipt['import_mismatch_indices']==np.flatnonzero(bits(source)!=bits(a['masked_import'])).tolist()
    assert receipt['forward_mismatch_indices']==np.flatnonzero(bits(source)!=bits(a['after_forward'])).tolist()
    with (sett/'trajectory.jsonl').open() as f:
        settling=[json.loads(line) for line in f]
    assert [r['step'] for r in settling]==list(range(129))
    end=settling[-1]
    first=[]; prev_time=-1; t0=float(source[0]); dt=0.002; max_clock_residual=0.
    archive_presence={key:0 for key in ['state','qacc_warmstart','act','qfrc_actuator','actuator_force','qpos','qvel','ctrl','support_contacts']}
    with (formal/'physics_trace.jsonl').open() as f:
        for i,line in enumerate(f):
            record=json.loads(line)
            assert record['step']==i and record['source_step']==i+end['step']
            assert record['model_sha256']==state['model_sha256'] and record['source_group_id']==state['source_group_id']
            t=record['simulation_time_s']; assert t>prev_time; prev_time=t
            max_clock_residual=max(max_clock_residual,abs(t-(t0+i*dt)))
            if i<=1:first.append(record)
            for key in archive_presence:archive_presence[key]+=int(key in record)
    n=i+1
    boundary,stepped=first
    assert n==receipt2['mj_step']+1
    assert end['simulated_seconds']==boundary['simulation_time_s']==source[0]
    for k,start in (('qpos',1),('qvel',16),('ctrl',44)):
        assert all(equal(source[start:start+len(state[k])],r[k]) for r in [state,observed,boundary])
    for key in ('robot_qpos','robot_qvel','actuator_position_reference','actuator_force','target_pos_m','target_quaternion_wxyz'):
        assert equal(end[key],boundary[key])
    assert end['run_id']!=boundary['run_id'] and end['source_group_id']==boundary['source_group_id']
    assert boundary['ctrl_writer_calls']==0 and stepped['ctrl_writer_calls']==1 and stepped['ctrl_value_change_calls']==0
    def pair_ids(x):return sorted((r['geom1'],r['geom2'],r['efc_address']) for r in x)
    assert pair_ids(end['support_contacts'])==pair_ids(boundary['support_contacts'])==pair_ids(arc['current'])
    assert all(r['active'] for r in end['support_contacts']+boundary['support_contacts'])
    support_keys=['position_m','normal_contact_frame','distance_m','force_torque_contact_frame','normal_force_n']
    st_contact={r['efc_address']:r for r in end['support_contacts']};form_contact={r['efc_address']:r for r in boundary['support_contacts']}
    pair_delta={key:max(float(np.max(np.abs(np.array(st_contact[k][key])-form_contact[k][key]))) for k in st_contact) for key in support_keys}
    check={'model_sha256':state['model_sha256'],'physical_source_group_id':state['source_group_id'],
       'independent_physical_sources_contributing_to_state_comparisons':1,'new_sources':0,
       'sha_verified_inputs':len(hashed),'four_vector_f64le_sha256':vector_hashes,'native_field_count':len(groups),
       'packed_components':len(rows),'total_bitwise_mismatch_vs_source':{k:int(np.count_nonzero(bits(x)!=bits(source))) for k,x in a.items()},
       'masked_forward_warmstart_max_abs_diff_mixed_units':float(np.max(abs(a['after_forward'][30:44]-source[30:44]))),
       'formal_historical_complete_restore_receipt':restore,'old_masked_receipt_status':receipt['result'],
       'source_time_s':source[0],'historical_settling_rows':len(settling),'historical_formal_rows':n,
       'formal_max_abs_nominal_clock_residual_s':max_clock_residual,'formal_presence_rows':archive_presence,
       'source_settling_step':end['step'],'formal_physics_steps':i,'formal_local_zero_source_step':boundary['source_step'],
       'formal_first_poststep_source_step':stepped['source_step'],'formal_last_source_step':record['source_step'],
       'formal_stop':record.get('guard_failure'),'settled_to_formal_boundary_contact_max_abs_differences':pair_delta,
       'formal_boundary_minus_settled_support_N':boundary['support_force_up_n']-end['support_force_up_n'],
       'boundary_actuator_force_bitwise_same_as_settled':equal(end['actuator_force'],boundary['actuator_force']),
       'control_torque_are_separate':'CTRL archived as six position references in rad + two in m; actuator_force is a post-forward solved output; na=0',
       'support_count':len(end['support_contacts']),'constraint_rows_at_boundary':boundary['constraint_count'],
       'unit_note':'Warmstart mixed dimensions have no physical aggregate; see per-index units.',
       'this_audit':{'mj_imports':0,'native_calls':0,'mj_steps':0,'forward_calls':0,'FCL_queries':0,'ctrl_writes':0,'dispatches':0,'exposures':0,'hardware_connections':0}}
    save(out/'physical_records.json',{'origin_settle_final':outline(end),'formal_initial_line':outline(boundary),
         'formal_first_post_integration':outline(stepped),'formal_stop':outline(record),'masked_historical_readback':arc,
         'formal_per_source_differences':pair_delta})
    save(out/'summary.json',check)
    print(json.dumps({k:check[k] for k in ('sha_verified_inputs','total_bitwise_mismatch_vs_source','historical_formal_rows','formal_presence_rows','settled_to_formal_boundary_contact_max_abs_differences','formal_boundary_minus_settled_support_N')}))


if __name__=='__main__':
    main()
