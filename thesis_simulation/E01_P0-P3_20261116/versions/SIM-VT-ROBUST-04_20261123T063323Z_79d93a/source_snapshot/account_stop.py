"""Postmortem of a single rejected binding call. Only file IO and NumPy arithmetic."""
from pathlib import Path
import ast, csv, hashlib, json, sys
import numpy as np
R=Path(__file__).resolve().parents[1]
A=Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04")
def read(p):return json.loads(p.read_bytes())
def out(name,data):
    with (R/name).open('x',encoding='utf-8') as f:
        json.dump(data,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n')
def rows(name,data,keys):
    with (R/name).open('x',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(data)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
p1=read(R/'restored_state/p1_isolation_before_restore.json'); intent=read(R/'restored_state/restore_attempt.json')
p0=read(R/'certificate_binding/identity.json'); cert=read(R/'certificate_binding/coverage.json')
assert p0['passed'] and p1['passed'] and len(p1['checks'])==10 and all(p1['checks'].values()) and intent['attempt']==1
log=(R/'isolation/child.log').read_text()
script=(R/'source_snapshot/restore_once.py').read_text()
assert 'TypeError: mj_setState(): incompatible function arguments' in log and 'flags.writeable' in log and 'mj.mj_setState(model,data,v,spec)' in log
assert 'v.flags.writeable=False' in script and read(R/'isolation/process_exit.json')['exit_code']==1
assert not (R/'restored_state/immediate_readback.json').exists()
assert sum(isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='mj_setState' for n in ast.walk(ast.parse(script)))==1
locked=read(A/'restore_design/locked_inputs.json');src=Path(locked['inputs']['settled']['path']);obs=Path(locked['inputs']['observed']['path']); layout=Path(locked['inputs']['state_layout']['path'])
assert all(sha(p)==locked['inputs'][k]['sha256'] for p,k in [(src,'settled'),(obs,'observed'),(layout,'state_layout')])
state=read(src);observed=read(obs);original=np.asarray(state['state'],dtype='<f8')
original.flags.writeable=False
proposed=np.array(original,dtype=np.float64,order='C',copy=True)
bits=lambda a:hashlib.sha256(a.astype('<f8',copy=False).tobytes()).hexdigest()
assert len(original)==146 and bits(proposed)==bits(original)==locked['integration_sha256'] and not np.shares_memory(proposed,original) and proposed.flags.c_contiguous and proposed.flags.writeable and not original.flags.writeable
out('state_readback/binding_argument_review.json',{'scope':'numpy-only, no MuJoCo call or new MjData','error_at':'Python pybind argument conversion before native function body','error_signature':next(line.strip() for line in log.splitlines() if 'flags.writeable' in line),'attempted_input_writeable':False,'proposed_independent_copy':{'expression':"np.array(archive, dtype=np.float64, order='C', copy=True)",'writeable':proposed.flags.writeable,'dtype':str(proposed.dtype),'size':int(proposed.size),'C_contiguous':proposed.flags.c_contiguous,'shares_memory_with_source':False,'float64_le_sha256':bits(proposed)},'native_execution_with_copy':'NOT_RUN','original_state_json_sha256':sha(src),'immutable_source_sha256_after':sha(src),'source_array_unchanged':bits(original)==bits(proposed),'native_header':str(A/'api_audit/upstream_3.2.3/include/mujoco/mujoco.h')+'#L414','python_signature_evidence':'isolation/child.log'})
with layout.open(encoding='utf-8-sig') as f: fields=list(csv.DictReader(f))
def table_desc(field):
    return {'field':field['field'],'offset0':field['offset'],'elements':field['size'],'source_f64le_sha256':bits(original[int(field['offset']):int(field['offset'])+int(field['size'])]),'post_import':'NOT_RUN','matched_slots':''}
fieldrows=[table_desc(f) for f in fields];rows('state_readback/state_fields.csv',fieldrows,list(fieldrows[0]))
rowlist=[]
for field in fields:
    for ix in range(int(field['offset']),int(field['offset'])+int(field['size'])):
        rowlist.append({'index0':ix,'group':field['field'],'source_f64':repr(float(original[ix])),'source_f64_bits_hex':format(original.view('<u8')[ix],'016x'),'post_import_value':'','bitwise_equal':''})
assert len(rowlist)==146
rows('state_readback/source_146_and_readback_availability.csv',rowlist,list(rowlist[0]))
counts={'python_mj_setState_attempts':1,'successful_mj_setState_returns':0,'native_mj_setState_entries_inferred_from_binding_rejection':0,'ctrl_slots_requested':8,'ctrl_slots_committed':0,'mj_forward_on_restored_instance':0,'warmstart_reapply':0,'mj_step':0,'external_actuator_dispatches':0,'ros_control_messages':0,'serial_hardware_commands':0,'controller_starts':0,'formal_motion':0,'physical_trials':0,'hardware_connections':0,'new_fcl_queries':0,'rgbd_exposures':0,'yolo_inferences':0,'new_renderings':0,'training':0}
out('results/zero_motion_receipt.json',{'counts':counts,'physics_time_integrated_s':0.0,'fresh_mjdata_time_s':p1['fresh_time'],'archive_time_s':float(original[0]),'post_import_time_s':None,'post_import_time_delta_s':None,'evidence_basis':{'attempts':'exclusively created restore_attempt.json, child.log shows the only setter call','native_entries':'type conversion refused by Python binding; no independent native call tracer attached','motion':'scrutiny of executed code, namespace/seccomp evidence, child exited at signature check','executed_FCL':'native launcher was not run; preparation only'},'namespace_receipt':'restored_state/p1_isolation_before_restore.json','exception':'isolation/child.log'})
out('restored_state/restore_receipt.json',{'status':'BLOCKED_AT_P2','p2_pass':False,'p3_pass':False,'method':'A','source_step':128,'source_state_sha256':bits(original),'historical_ctrl':state['ctrl'],'fresh_ctrl':p1['fresh_ctrl'],'ctrl_write_attempts':1,'successful_calls':0,'ctrl_committed':0,'stages':{'fresh':{'time_s':p1['fresh_time'],'ctrl':p1['fresh_ctrl']},'post_import_readback':'NOT_RUN','post_forward':'NOT_RUN','warmstart_reapplied':'NOT_RUN','final_restored_state':None},'actual_matching_slots_of_146':None,'source_q8_from_archive_only':observed['qpos'][:8],'restored_q8':None,'q8':None,'carton_free_qpos':None,'retry_allowed_this_version':False})
out('results/decision.json',{'zero_motion_restore_and_static_pose_check':'BLOCKED_AT_P2','code':'PYBIND_REQUIRES_WRITABLE_INPUT_ARRAY','isolation':'PASS','full_state_import':'BLOCKED','source_fcl':'NOT_RUN','A_W_B_fcl':'NOT_RUN','archived_continuous_certificate_binding':cert['archived_fixed_finger_path_binding'],'actual_finger_scope':'PARTIAL','dynamic_motion_admission':'BLOCKED','formal_M0_M6':'HOLD','next_authorized_motion':None,'same_version_retries_remaining':0})
mat=[]
def add(k,s,why,f):mat.append(dict(item=k,status=s,evidence=why,source=f))
add('ISOLATION','PASS','10/10 pre-setter checks passed','restored_state/p1_isolation_before_restore.json')
add('MODEL_IDENTITY','PASS','Production model, scene, meshes, original ACM, runtime, headers and fixed commit verified','certificate_binding/identity.json')
add('SOURCE_STATE_IDENTITY','PASS','Sealed 146-scalar little-endian SHA-256 and two source records agree','state_readback/binding_argument_review.json')
add('CTRL_RESTORE','BLOCKED','1 Python attempt, 0 success, 8 requested, 0 committed','isolation/child.log')
add('FULL_STATE_146','BLOCKED','No post-import vector, so no 146-element readback comparison','restored_state/restore_receipt.json')
for k,why in [('ZERO_TIME_ADVANCE','0 s integrated; restored timestamp comparison unavailable'),('ZERO_MJ_STEP','0 integration calls'),('ZERO_EXTERNAL_DISPATCH','0 dispatched commands; isolated file-only process')]:add(k,'PASS',why,'results/zero_motion_receipt.json')
add('SOURCE_FCL','NOT_RUN','No recovered q8 to bind to a new native query','source_fcl/query_status.json')
for pose in 'AWB':
    for kind,name in [('N','NOMINAL'),('S','SOURCE')]:add('POSE_'+pose+'_'+name+'_FINGER','NOT_RUN','P2 stopped before native query or independent FK','pose_'+pose+'/query_status.json')
add('PATH_HASH','PASS','37,617 rows and frozen A/W/B hash binding','certificate_binding/identity.json')
add('CONTINUOUS_CERTIFICATE_BINDING','PASS','Archive binding for the fixed nominal fingers only','certificate_binding/coverage.json')
add('ACTUAL_FINGER_SCOPE','PARTIAL','Source-offset transfer conditional; 13,929/22,835 old steps outside','certificate_binding/coverage.json')
assert len(mat)==18
rows('results/验收矩阵.csv',mat,list(mat[0]))
out('results/acceptance.json',mat)
poses=[]
for label,config,posekind in [('source','S','actual at archived step 128')]+[(p,c,'frozen arm / nominal fingers' if c=='N' else 'frozen arm / counterfactual fixed source fingers') for p in 'AWB' for c in ['N','S']]:
    archive=next((r for r in p0['endpoint_records'] if r['name']==label),None)
    ref=archive['q8'][:6] if archive else observed['qpos'][:6]
    fingers=observed['qpos'][6:8] if config=='S' else [-.025,.025]
    poses.append({'pose':label,'finger_config':config,'meaning':posekind,'frozen_path_row0':archive['row'] if archive else None,'planned_q8_archive_only':ref+fingers,'actual_query_q8_sha256':None,'native_fcl':'NOT_RUN','independent_fk':'NOT_RUN','min_distance_mm':None,'colliding_pairs':None,'current_finger_limit_outcome':None,'camera_optical_center':None,'projected_fraction':None})
for p in ['source','A','W','B']:
    loc='source_fcl' if p=='source' else 'pose_'+p
    out(loc+'/query_status.json',{'planned':[x for x in poses if x['pose']==p],'actual_queries':0,'reason':'P2 binding error; P3 prerequisite unmet'})
out('finger_comparison/静态比较状态.json',{'plan':poses,'actual_queries':0,'native_collision_comparisons':None,'source_offset_um':cert['actual_finger_error_um_at_source128'],'no_current_FCL_or_FK_data':True})
out('experiment_manifest.json',{'task':'SIM-VT-ROBUST-04','version':R.name,'outcome':'BLOCKED_AT_P2','P0_path':'certificate_binding/identity.json','P1_path':'restored_state/p1_isolation_before_restore.json','P2_path':'restored_state/restore_receipt.json','traceback':'isolation/child.log','counts':counts,'acceptance':'results/acceptance.json','certificate':'certificate_binding/coverage.json','future_motion_permission':False,'created_in_this_version':True})
