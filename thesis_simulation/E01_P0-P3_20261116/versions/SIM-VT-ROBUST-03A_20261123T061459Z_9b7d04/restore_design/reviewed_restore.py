"""Design implementation for a future, separately authorized source-state review.

This module has no executable restore entry point. No controller, worker, FCL subprocess,
simulation step or hardware API is linked. The caller must externally validate the
operator's new authorization and provide its pinned receipt and design digest.
"""
import hashlib
import json
import os
import sys
from pathlib import Path

HERE=Path(__file__).resolve().parent
VARIANT_CTRL={'A':1,'B':1,'C':0}
ORDER=('TIME','QPOS','QVEL','ACT','WARMSTART','CTRL','QFRC_APPLIED','XFRC_APPLIED','EQ_ACTIVE','MOCAP_POS','MOCAP_QUAT','USERDATA','PLUGIN')

def need(condition,reason):
    if not condition:raise RuntimeError(reason)

def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as stream:
        for block in iter(lambda:stream.read(1<<20),b''):h.update(block)
    return h.hexdigest()

def checked_future_scope(operator_receipt,expected_sha256,method,locked):
    """An outer future launcher must verify the actual authorization; a local JSON does not grant it."""
    need(method in VARIANT_CTRL,'UNKNOWN_METHOD')
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','OFFLINE_ISOLATION_REQUIRED')
    root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True)
    need(HERE.parent!=root and HERE.parent not in root.parents and HERE.parent.parent in root.parents,'FUTURE_INDEPENDENT_SSD_OUTPUT_REQUIRED')
    need(os.environ.get('OFFLINE_ALLOW_OWN_LOOPBACK')=='0','NETWORK_MUST_BE_DISABLED')
    host=os.environ.get('INTEGRATED_HOST_NET_NS');need(host and os.readlink('/proc/self/ns/net')!=host,'HOST_NETWORK_NOT_ISOLATED')
    status=dict(line.split(':',1) for line in Path('/proc/self/status').read_text().splitlines() if ':' in line)
    need(status['NoNewPrivs'].strip()=='1' and status['Seccomp'].strip()=='2','PROCESS_SANDBOX_INACTIVE')
    policy=json.loads((root/'seccomp.json').read_text())
    need(policy.get('installed') and policy.get('no_new_privs') and policy.get('network_syscalls_permitted') is False and {'socket','connect'}.issubset(policy.get('denied',[])),'NETWORK_FILTER_INACTIVE')
    need(not any(p.name.startswith(('ttyUSB','ttyACM','video','alicia_')) for p in Path('/dev').iterdir()),'HARDWARE_DEVICE_AVAILABLE')
    receipt=Path(operator_receipt).resolve(strict=True)
    need(len(expected_sha256)==64 and digest(receipt)==expected_sha256,'FUTURE_AUTHORIZATION_FILE_UNBOUND')
    authority=json.loads(receipt.read_text())
    required=dict(scope='isolated_source_state_readback_only',method=method,design_sha256=digest(Path(__file__)),
                  source_state_sha256=locked['integration_sha256'],locked_inputs_sha256=digest(HERE/'locked_inputs.json'),
                  allowed_ctrl_restore_events=VARIANT_CTRL[method],allowed_ctrl_restore_elements=8*VARIANT_CTRL[method],
                  allowed_integrations=0,allowed_dispatches=0,allow_hardware=False,allow_network=False)
    need(all(authority.get(k)==v for k,v in required.items()),'FUTURE_SCOPE_MISMATCH')
    need(authority['output_directory']==str(root) and receipt.is_relative_to(root) if hasattr(receipt,'is_relative_to') else authority['output_directory']==str(root) and root in receipt.parents,'FUTURE_SCOPE_LOCATION_MISMATCH')

def callbacks_absent(mj):
    for category in ('control','passive','act_dyn','act_gain','act_bias','contactfilter','sensor','time'):
        getter=getattr(mj,'get_mjcb_'+category,None)
        need(getter is not None and getter() is None,'CALLBACK_PRESENT_OR_UNCHECKED_'+category)

def fingerprint(np,values):
    return hashlib.sha256(np.asarray(values,dtype='<f8').tobytes()).hexdigest()

def diff_slots(np,reference,actual):
    need(reference.shape==actual.shape,'STATE_SHAPE_CHANGED')
    return np.flatnonzero(reference.view('<u8')!=actual.view('<u8')).tolist()

def future_isolated_review(*,operator_receipt,expected_authorization_sha256,method):
    """Caller receives only an ordinary data receipt following data destruction; never native objects."""
    log={'method':method,'status':'PENDING','motion_authority':False,'new_command_targets':0,
         'calls':{'set_state_attempts':0,'set_state_completions':0,'ctrl_restore_attempts':0,'ctrl_restore_completions':0,
                  'ctrl_slots_requested':0,'ctrl_slots_committed':0,'warmstart_reapply':0,'forward':0,'integrations':0,
                  'worker_starts':0,'hardware_connections':0,'fcl_queries':0},'stages':{}}
    cnt=log['calls'];data=None;model=None
    try:
        locked=json.loads((HERE/'locked_inputs.json').read_text())
        checked_future_scope(operator_receipt,expected_authorization_sha256,method,locked)
        inputs={name:Path(v['path']) for name,v in locked['inputs'].items()}
        for key,path in inputs.items():
            need(digest(path)==locked['inputs'][key]['sha256'],'SOURCE_IDENTITY_CHANGED_'+key)
        state=json.loads(inputs['settled'].read_text());obs=json.loads(inputs['observed'].read_text())
        need(obs['fresh_state_sha256']==digest(inputs['settled']),'SOURCE_PAIR_MISMATCH')
        need(state['source_step']==obs['source_step']==128 and state['source_group_id']==obs['physical_source_group_id']==locked['source_group'],'SOURCE_STEP_OR_GROUP_CHANGED')
        need(state['model_sha256']==obs['model_sha256']==digest(inputs['model_xml']),'MODEL_BINDING_CHANGED')
        need('mujoco' not in sys.modules,'ISOLATED_FRESH_INTERPRETER_REQUIRED')
        cfg=json.loads(inputs['runtime_configuration'].read_text());sys.path.insert(0,cfg['mujoco_path'])
        # This import is reachable only in the separately authorized future process.
        import numpy as np
        import mujoco as mj
        need(mj.__version__=='3.2.3' and Path(mj.__file__).resolve()==inputs['runtime___init__.py'].resolve(),'WRONG_MUJOCO_RUNTIME')
        callbacks_absent(mj)
        model=mj.MjModel.from_xml_path(str(inputs['model_xml']))
        need((model.nq,model.nv,model.nu,model.na,model.nplugin)==(15,14,8,0,0),'MODEL_DIMENSIONS_OR_PLUGIN')
        data=mj.MjData(model)
        full=int(mj.mjtState.mjSTATE_INTEGRATION);control=int(mj.mjtState.mjSTATE_CTRL)
        warm=int(mj.mjtState.mjSTATE_WARMSTART);masked=full & ~control
        need((full,masked,control,warm)==(8191,8159,32,16),'STATE_MASK_CHANGED')
        v=np.asarray(state['state'],dtype='<f8')
        need(v.shape==(146,) and np.isfinite(v).all() and fingerprint(np,v)==locked['integration_sha256']==obs['integration_f64le_sha256']==fingerprint(np,obs['state']),'STATE_IDENTITY')
        slices={};offset=0
        for key in ORDER:
            bit=int(getattr(mj.mjtState,'mjSTATE_'+key));size=mj.mj_stateSize(model,bit)
            slices[key]=slice(offset,offset+size);offset+=size
        need(offset==146 and slices['CTRL']==slice(44,52) and slices['WARMSTART']==slice(30,44),'SOURCE_LAYOUT_MISMATCH')
        need(mj.mj_stateSize(model,full)==146 and mj.mj_stateSize(model,masked)==138,'STATE_SIZE_CHANGED')
        u=v[slices['CTRL']].copy();u.flags.writeable=False;w=v[slices['WARMSTART']].copy();w.flags.writeable=False
        need(fingerprint(np,u)==locked['ctrl_bytes_sha256']==fingerprint(np,state['ctrl'])==fingerprint(np,obs['ctrl']),'SOURCE_CTRL_MISMATCH')
        need(np.all(model.actuator_ctrllimited) and np.all(u>=model.actuator_ctrlrange[:,0]) and np.all(u<=model.actuator_ctrlrange[:,1]),'SOURCE_REFERENCE_OUTSIDE_ACTUATOR_LIMITS')
        need(not np.any(v[slices['QFRC_APPLIED']]) and not np.any(v[slices['XFRC_APPLIED']]),'SOURCE_APPLIED_FORCE')
        def get(bits):
            a=np.empty(mj.mj_stateSize(model,bits),dtype=np.float64);mj.mj_getState(model,data,a,bits);return a
        def set_archived(values,bits):
            if bits&control:
                cnt['ctrl_restore_attempts']+=1;cnt['ctrl_slots_requested']+=8
                need(cnt['ctrl_restore_attempts']==1 and method in ('A','B'),'EXCESS_CTRL_RESTORE')
                expected=v if bits==full else u
                need(bits in (full,control) and fingerprint(np,expected)==fingerprint(np,values),'UNAUTHORISED_CONTROL_CONTENT')
            cnt['set_state_attempts']+=1
            mj.mj_setState(model,data,values,bits)
            cnt['set_state_completions']+=1
            if bits&control:
                need(not diff_slots(np,u,get(control)),'CTRL_READBACK_MISMATCH')
                cnt['ctrl_restore_completions']+=1;cnt['ctrl_slots_committed']+=8
        def point(label):
            a=get(full)
            log['stages'][label]={'sha256':fingerprint(np,a),'mismatch_indices':diff_slots(np,v,a),'ctrl_values':get(control).tolist(),'time':float(data.time)}
            return a
        fresh=point('fresh')
        need(not np.any(fresh[slices['CTRL']]),'FRESH_CTRL_NOT_ZERO')
        if method=='A':
            set_archived(v,full)
        else:
            partial=np.concatenate([v[sl] for key,sl in slices.items() if key!='CTRL'])
            set_archived(partial,masked)
            tmp=point('masked_import');need(diff_slots(np,v,tmp)==list(range(44,52)),'NON_CTRL_IMPORT_MISMATCH')
            if method=='B':set_archived(u,control)
        before=point('after_import');expected=before.copy()
        required_mismatch=list(range(44,52)) if method=='C' else []
        need(diff_slots(np,v,before)==required_mismatch,'EXACT_IMPORT_UNAVAILABLE')
        need(fingerprint(np,data.qpos)==fingerprint(np,state['qpos']) and fingerprint(np,data.qvel)==fingerprint(np,state['qvel']),'QPOS_OR_QVEL')
        callbacks_absent(mj);cnt['forward']+=1;mj.mj_forward(model,data);callbacks_absent(mj)
        after=point('after_forward');changed=diff_slots(np,expected,after)
        need(all(30<=k<44 for k in changed) and np.isfinite(after).all(),'FORWARD_CHANGED_NON_WARMSTART_OR_NONFINITE')
        need(sum(int(n.number) for n in data.warning)==0,'FORWARD_WARNING')
        log['forward_changed_slots']=changed
        log['forward_warmstart_max_abs_change']=float(np.max(abs(after[slices['WARMSTART']]-w)))
        if changed and method in ('A','B'):
            set_archived(w,warm);cnt['warmstart_reapply']+=1
        final=point('final')
        if method=='C':
            need(not np.any(get(control)) and cnt['ctrl_slots_committed']==0,'UNEXPECTED_CTRL_CHANGE')
            log['status']='PARTIAL_ZERO_CTRL_GEOMETRY_ONLY'
            log['ctrl_metadata_only_sha256']=fingerprint(np,u)
        else:
            need(not diff_slots(np,v,final) and cnt['ctrl_restore_completions']==1 and cnt['ctrl_slots_committed']==8,'FULL_STATE_CONFIRMATION_FAILED')
            log['status']='FULL_STATE_BITWISE_RESTORED'
        log['temporary_data_only']=True;log['derived_geometry_q8']=list(map(float,data.qpos[:8]))
        log['stored_ctrl_integration_time_s']=float(data.time)
        # A separately permitted static FCL consumer may read these values with the original
        # model/scene/state identity. No process or scene contract is created by this function.
        log['fcl_input_identity']={'model_sha256':state['model_sha256'],'observed_source_sha256':digest(inputs['observed']),
                 'source_step':state['source_step'],'source_group':state['source_group_id']}
    except Exception as exc:
        log['status']='STOP';log['stop_reason']=type(exc).__name__+': '+str(exc)
    finally:
        data=None;model=None
    return log

if __name__=='__main__':
    raise SystemExit('DESIGN_ONLY_NO_DISPATCH: no restore CLI. This version contains no future authorization.')

