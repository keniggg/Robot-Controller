"""Independent file-only bit and guard accounting. Does not import a robotics runtime."""
import csv
import hashlib
import json
from pathlib import Path
import numpy as np

R=Path(__file__).resolve().parents[1]
V=R.parent
P=V/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
def j(p):return json.loads(Path(p).read_bytes())
def h(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def b(x):return np.asarray(x,dtype='<f8').tobytes(order='C')
def H(x):return hashlib.sha256(b(x)).hexdigest()
def write(path,val):
    with (R/path).open('x',encoding='utf-8') as f:json.dump(val,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n')
def csvwrite(path,rows):
    with (R/path).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,rows[0]);w.writeheader();w.writerows(rows)
def main():
    origin=j(P/'restore_design/locked_inputs.json')
    def locked(k):
        s=origin['inputs'][k];p=Path(s['path']);assert h(p)==s['sha256'];return p
    source=j(locked('settled'));observed=j(locked('observed'))
    with locked('state_layout').open(encoding='utf-8-sig') as f:slices=list(csv.DictReader(f))
    stage=j(R/'restored_state/restore_receipt.json'); iso=j(R/'restored_state/p1_isolation_before_restore.json')
    call=stage['calls']; assert stage['post_restore_stage_verified'] and stage['source_file_unchanged_after'] and not any(stage['warnings'])
    assert all(iso['checks'].values()) and iso['fresh_time']==0 and all(j(R/'restored_state/buffer_precheck.json')['checks'].values())
    assert call['full_setstate_attempts']==call['successful_setstate']==call['ctrl_restore_attempts']==1 and call['ctrl_scalars_committed']==8 and call['mj_step']==0
    with np.load(R/'restored_state/state_vectors.npz',allow_pickle=False) as data:v={k:data[k] for k in data.files}
    ref=v['historical']
    assert b(ref)==b(source['state'])==b(observed['state']) and H(ref)==origin['integration_sha256']
    for k in ['immediate','after_fk','final_readonly']:assert b(v[k])==b(ref)
    changed=np.where(v['after_forward'].view('<u8')!=ref.view('<u8'))[0].tolist()
    assert changed==stage['forward_changed_slots'] and all(30<=i<44 for i in changed)
    fields=[]
    for field in slices:
        off,n=int(field['offset']),int(field['size'])
        sl=slice(off,off+n)
        row={'group':field['field'],'bit':field['bit'],'offset0':off,'slots':n}
        for k,arr in v.items():
            row[k+'_f64le_sha256']=H(arr[sl]);row[k+'_equal_count']=int(np.count_nonzero(arr[sl].view('<u8')==ref[sl].view('<u8')))
        fields.append(row)
    assert len(fields)==13 and sum(z['slots'] for z in fields)==146
    csvwrite('state_readback/13_groups.csv',fields)
    ctrl=[];names=['Joint%d'%i for i in range(1,7)]+['left_finger','right_finger']
    for i,k in enumerate(names):
        a={'actuator_joint':k,'unit':'rad' if i<6 else 'm'}
        for name,arr in v.items():a[name]=float(arr[44+i])
        a['bitwise_equal_all_post_import']=all(b(arr[44+i])==b(ref[44+i]) for name,arr in v.items() if name!='fresh')
        ctrl.append(a)
    csvwrite('state_readback/CTRL.csv',ctrl)
    contact=j(R/'restored_state/forward_contact_actuator.json')
    historical_file=locked('settled').parent/'trajectory.jsonl'
    historical_sha=h(historical_file)
    idx=dict((line.split('  ',1)[1],line[:64]) for line in (historical_file.parents[2]/'SHA256SUMS').read_text().splitlines() if '  ' in line)
    assert historical_sha==idx[str(historical_file.relative_to(historical_file.parents[2]))]
    hist=[jrow for line in historical_file.open() for jrow in [json.loads(line)] if jrow.get('step')==128]
    assert len(hist)==1;old=hist[0]
    assert old['model_sha256']==stage['model_sha256'] and b(old['robot_qpos'])==b(stage['q8']) and b(stage['qpos'])==b(observed['qpos'])
    assert b(old['actuator_position_reference'])==b(stage['historical_ctrl']) and old['constraint_count']==contact['nefc']
    contacts=contact['contacts'];histpairs=old['all_pairs']
    assert len(histpairs)==len(contacts) and all(c['geom_names']==['target_obb','carton_work_support_geom'] and c['efc_address']>=0 and c['contact_frame_force_torque'][0]>0 for c in contacts)
    errors=[]
    for c,a in zip(contacts,histpairs):
        assert c['geom_ids']==[a['geom1'],a['geom2']]
        errors.append(max(abs(np.asarray(c['contact_frame_force_torque'])-a['force_torque_contact_frame'])))
    checks={'phase':'static derived at source step 128, after forward','active_support_contact_points':len(contacts),'constraint_rows':contact['nefc'],'total_normal_N':sum(c['contact_frame_force_torque'][0] for c in contacts),'archived_support_up_N':old['support_force_up_n'],'max_abs_contact_wrench_component_difference':float(max(errors)),'actuator_activation_elements':len(contact['activation']),'max_abs_actuator_force_difference':float(np.max(np.abs(np.asarray(contact['actuator_force'])-old['actuator_force']))),'archive_trajectory':str(historical_file),'archive_trajectory_sha256':historical_sha,'solver_output_time_s':contact['time_s'],'robot_target_contacts':0}
    write('state_readback/source_support_comparison.json',checks)
    write('state_readback/independent_state_check.json',{'status':'PASS','state_spec':stage['state_spec'],'source_time_s':v['immediate'][0],'integrated_s':stage['integration_time_advance_s'],'stages':{k:{'hash':H(arr),'matching_slots':int(np.count_nonzero(arr.view('<u8')==ref.view('<u8'))),'time_s':float(arr[0])} for k,arr in v.items()},'changed_by_forward':changed,'restored_warmstart_slots':call['warmstart_only_scalars'],'max_warmstart_abs_delta':float(np.max(np.abs(v['immediate'][30:44]-v['after_forward'][30:44]))),'warnings':stage['warnings'],'restored_q8_f64le_sha256':H(stage['q8']),'source_f64le_sha256':H(ref),'all_source_slots_checked':146,'model_sha256':stage['model_sha256']})
    write('results/zero_motion.json',{'process_exit_code':j(R/'isolation/process_exit.json')['exit_code'],'simulation_time_after_import_s':float(v['immediate'][0]),'simulation_time_at_last_read_s':float(v['final_readonly'][0]),'physical_time_advanced_s':stage['integration_time_advance_s'],'physical_trial_count':0,'counts':call,'ros_transport':'no controllers or external dispatch; native geometry uses an isolated process','new_hardware_commands':0,'native_processes_integrate_or_send_commands':False,'source':'restored_state/restore_receipt.json','model_compile_and_data_allocation':True,'new_dynamic_control_reference':False})
if __name__=='__main__':main()
