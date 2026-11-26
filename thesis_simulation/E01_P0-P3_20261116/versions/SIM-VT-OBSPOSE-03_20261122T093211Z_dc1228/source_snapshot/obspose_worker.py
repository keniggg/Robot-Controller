"""Paired static-exposure task on the original headless no-contact worker."""
import json, os, time, traceback
from collections import deque
from pathlib import Path
from simulation_validation.research_control_handoff import COLLISION_MODEL, GUARD_LIMITS, NAMES, SUPPORT, STILL, b64_equal, command_legal, crop, feedback_legal, need
from simulation_validation.a_dynamic_model import load_engine
from simulation_validation.cad_aperture import CadAperture
from simulation_validation.evidence import reference, sha256_file, write_new
from simulation_validation.research_carton_characterization import Capture, angle
from simulation_validation.research_carton_settling import _audit_pair, _check_platform, _finite, _row
from simulation_validation.research_fixed_fixture import validate_static_geometry
from simulation_validation.trajectory_component import motion_contact_failure

def run(argv, *,step_engine,write_reference,check_stop_deadline):
    D=Path(__file__).resolve().parents[1]
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    need(os.environ.get('INTEGRATED_SANDBOX')=='1' and out.parent==D/'raw/physics' and argv[0]=='--research-obspose','OBSPOSE_ISOLATION')
    run_id=D.name+'_formal_001'
    preflight=out.name.startswith('preflight_')
    need(preflight or out.name=='formal_001','OBSPOSE_RUN_ID')
    cfg_path=D/'plans'/('contract_'+out.name+'.json')
    cfg=json.loads(cfg_path.read_bytes())
    def locked(key):
        path=Path(cfg['files'][key]['path'])
        need(sha256_file(path)==cfg['files'][key]['sha256'],'OBSPOSE_SOURCE_CHANGED:'+key)
        return path
    def read(key):return json.loads(locked(key).read_bytes())
    for key in cfg['files']:locked(key)
    source=read('source'); settlement=read('settling'); old_terminal=settlement['terminal_observation']
    source_dir=locked('settling').parent
    original=read('policy'); geometry=locked('geometry'); fixture=read('fixture')
    settle_receipt=read('settle_receipt'); nominal=read('nominal')
    model_path=locked('model'); selected=read('selected'); design=read('physical')
    need(settlement['passed'] is True and settlement['status']=='CHARACTERIZATION_PASS' and settlement['guard_failure'] is None and
         settlement['snapshot']['sha256']==sha256_file(locked('settled_snapshot')) and
         source['model_sha256']==COLLISION_MODEL==sha256_file(model_path) and source['source_group_id'].startswith(D.name) and
         source['is_independent_source_group'] and source['source_step']==settlement['steps'] and
         original['robot_limits']==GUARD_LIMITS and read('geometric')['passed'] and read('native')['passed'] and
         read('restored')['passed'] and cfg['source_group_id']==source['source_group_id'] and
         selected['A']['id']=='A-J10-J30-ROOT5' and selected['B']['id']=='B-OP-compromise-925-0',
         'OBSPOSE_SOURCE_AND_ADMISSION')
    need(fixture['scope']=='synthetic_simulation_only' and fixture['allowed_pair']==['base_link','observed_support'],'OBSPOSE_FIXTURE')
    source_vector_raw=read('settled_snapshot')['state']
    need(source['state']==source_vector_raw,'OBSPOSE_SETTLED_VECTOR_IDENTITY')
    STEP=source['source_step'];START_TIME=source['simulation_time_s'];DT=design['dt_s'];CAMERA='unknown_rgbd'
    mj,np,engine=load_engine()
    need(np.__version__=='1.24.4' and mj.__version__=='3.2.3' and DT==.002 and original['dt_s']==DT,'OBSPOSE_ENGINE')
    with np.load(locked('packet'),allow_pickle=False) as z:
        packet=z['refs'].copy(); phases=z['phase'].astype(str).tolist(); steps=z['step'].copy()
    need(steps.tolist()==list(range(len(packet))) and 0<len(packet)<=design['max_reference_samples'] and packet.shape==(len(phases),8) and np.isfinite(packet).all(),'OBSPOSE_PACKET')
    need(b64_equal(np,packet[0],source['ctrl']) and np.all(packet[:,6:]==[-.025,.025]),'OBSPOSE_REFERENCE_CONTINUITY_OR_APERTURE')
    need(packet.shape[0]==cfg['exact_packet_rows'] and sha256_file(locked('packet'))==cfg['packet_sha256'],'OBSPOSE_PACKET_COUNT_IDENTITY')
    required=design['reference_phase_order']
    compressed=[p for i,p in enumerate(phases) if i==0 or phases[i-1]!=p]
    need(compressed==required,'OBSPOSE_PHASE_ORDER:'+str(compressed))
    exposure_steps={}
    for pose_name in ('A','B'):
        indices=np.flatnonzero(np.array(phases)=='hold_'+pose_name)
        need(len(indices)==667 and np.max(np.abs(packet[indices,:6]-selected[pose_name]['q_rad']))<=1e-10,'OBSPOSE_HOLD_TARGET')
        for th in design['exposure_local_steps_from_first_hold']:
            exposure_steps[int(indices[th])]=pose_name
    need(len(exposure_steps)==10,'OBSPOSE_EXPOSURE_PLAN')
    packet.flags.writeable=False
    started=time.monotonic();deadline=started+design['wall_limit_s']
    def stop_check():check_stop_deadline(out,run_id,deadline)
    model = mj.MjModel.from_xml_path(str(model_path))
    data = mj.MjData(model)
    spec = mj.mjtState.mjSTATE_INTEGRATION
    need((model.nq, model.nv, model.nu, model.nmocap) == (15,14,8,1) and model.opt.timestep == DT and
         model.opt.integrator == mj.mjtIntegrator.mjINT_IMPLICITFAST and int(spec) == source['state_spec'] == 8191 and
         mj.mj_stateSize(model, spec) == 146, 'OBS_COMPILED_MODEL_MISMATCH')

    B, J, A, G, C = (mj.mjtObj.mjOBJ_BODY, mj.mjtObj.mjOBJ_JOINT, mj.mjtObj.mjOBJ_ACTUATOR,
                     mj.mjtObj.mjOBJ_GEOM, mj.mjtObj.mjOBJ_CAMERA)

    def find(kind, name):
        i = mj.mj_name2id(model, kind, name)
        need(i >= 0, 'OBS_MISSING_MODEL_NAME:'+name)
        return i

    target, support, palm = (find(B, b) for b in ('diagnostic_target','detected_support','Link6'))
    camera = find(C, CAMERA)
    jid = [find(J, n) for n in NAMES]
    aid = [find(A, n+'_act') for n in NAMES]
    qa, va = model.jnt_qposadr[jid], model.jnt_dofadr[jid]
    need(len(set(jid)) == len(set(aid)) == 8 and aid == list(range(8)) and
         all(int(model.actuator_trnid[a,0]) == j for a,j in zip(aid,jid)) and
         all(model.actuator_ctrllimited[a] and model.actuator_forcelimited[a] for a in aid) and
         all(model.jnt_limited[j] and model.jnt_type[j] ==
             (mj.mjtJoint.mjJNT_HINGE if k < 6 else mj.mjtJoint.mjJNT_SLIDE) for k,j in enumerate(jid)),
         'OBS_REFERENCE_OWNER_MISMATCH')
    source_vector = np.asarray(source['state'], dtype=np.float64)
    need(source_vector.shape == (146,) and np.isfinite(source_vector).all(), 'OBS_SOURCE_VECTOR_INVALID')

    def integration_state():
        values = np.empty(146, dtype=np.float64)
        mj.mj_getState(model, data, values, spec)
        return values

    mj.mj_setState(model, data, source_vector, spec)
    need(b64_equal(np, source_vector, integration_state()) and data.time == START_TIME and
         all(b64_equal(np, getattr(data,k), source[k]) for k in ('qpos','qvel','ctrl')) and
         not np.any(data.qfrc_applied) and not np.any(data.xfrc_applied), 'OBS_EXACT_RESTORE_MISMATCH')
    warmstart_spec = mj.mjtState.mjSTATE_WARMSTART
    warmstart = np.empty(mj.mj_stateSize(model, warmstart_spec), dtype=np.float64)
    mj.mj_getState(model, data, warmstart, warmstart_spec)
    offset = sum(mj.mj_stateSize(model, getattr(mj.mjtState, 'mjSTATE_'+field))
                 for field in ('TIME','QPOS','QVEL','ACT'))
    warm_slice = slice(offset,offset+len(warmstart))
    need(b64_equal(np,warmstart,source_vector[warm_slice]), 'OBS_RESTORE_WARMSTART_LAYOUT_MISMATCH')
    mj.mj_forward(model, data)
    after_forward = integration_state()
    warm_after = np.empty_like(warmstart)
    mj.mj_getState(model, data, warm_after, warmstart_spec)
    need(b64_equal(np,after_forward[warm_slice],warm_after) and
         b64_equal(np,after_forward[:offset],source_vector[:offset]) and
         b64_equal(np,after_forward[warm_slice.stop:],source_vector[warm_slice.stop:]) and
         data.time == START_TIME and _finite(data,np) and np.isfinite(warm_after).all() and
         not any(w.number for w in data.warning), 'OBS_POST_FORWARD_NON_WARMSTART_STATE_CHANGED')
    warmstart_reapplied = not b64_equal(np,warm_after,warmstart)
    if warmstart_reapplied:
        # Forward solves derived constraints and refreshes its own numerical
        # initial guess. Restore only that field from the source before taking
        # the first snapshot or writing a command. No state writes while stepping.
        mj.mj_setState(model,data,warmstart,warmstart_spec)
    need(b64_equal(np,source_vector,integration_state()), 'OBS_FULL_STATE_NOT_EXACT_AFTER_WARMSTART_RESTORE')
    restore_receipt = dict(stage='before_any_physical_step_or_reference_write',source_state_size=len(source_vector),
        exact_initial_import=True,exact_except_warmstart_after_diagnostic_forward=True,
        warmstart_only_source_values_reapplied=warmstart_reapplied,warmstart_offset=offset,
        warmstart_difference_count=int(np.count_nonzero(warmstart.view(np.uint64)!=warm_after.view(np.uint64))),
        warmstart_max_abs_diff=float(np.max(np.abs(warmstart-warm_after),initial=0.)),
        full_vector_exact_after_reapplication=True,restored_clock_s=float(data.time),
        derived_forward_warning_count=sum(int(w.number) for w in data.warning))
    write_new(out/'restore_verification.json',restore_receipt)
    source_ctrl = data.ctrl.copy()
    source_ctrl.flags.writeable = False
    bounds, qbounds = model.actuator_ctrlrange[aid], model.jnt_range[jid]
    need(command_legal(np,source_ctrl,bounds) and feedback_legal(np,data.qpos[qa],qbounds) and
         all(b64_equal(np,data.qpos[qa],old_terminal[k]) for k in ('robot_qpos',)) and
         b64_equal(np,data.qvel[va],old_terminal['robot_qvel']), 'OBS_REAL_STATE_OR_CTRL_RANGE')
    owner = engine.MujocoDigitalTwinBackend(ros_sync_joint_states=False)
    owner._mujoco = mj
    c = dict(mj=mj,np=np,model=model,backend=owner,joints=jid,actuators=aid,targets=source_ctrl,
             target_id=target,spec=spec,manifest={'model_sha256':COLLISION_MODEL},research_fixed_fixture=fixture)
    fixed = validate_static_geometry(c,data)
    need(fixed == settle_receipt['fixture_geometry'], 'OBS_CURRENT_FIXTURE_GEOMETRY_MISMATCH')
    roles = _audit_pair(c,data)
    up = -model.opt.gravity/np.linalg.norm(model.opt.gravity)
    baseline = dict(pos=data.xpos[target].copy(),quat=data.xquat[target].copy(),ctrl=source_ctrl,targets=source_ctrl,
                    mocap_pos=data.mocap_pos.copy(),mocap_quat=data.mocap_quat.copy())
    cap = Capture(c,data,roles,original,geometry)
    cap.established = True
    nom = np.asarray(nominal['private_object_position_m'],float)
    nomq = np.asarray(nominal['private_object_quaternion_wxyz'],float)
    need(nom.shape == (3,) and nomq.shape == (4,), 'OBS_NOMINAL_SUPPORT_GEOMETRY_INVALID')
    tj = find(J,'diagnostic_target_free')
    tq, tv = int(model.jnt_qposadr[tj]), int(model.jnt_dofadr[tj])
    fingers = [find(B,'Link7'),find(B,'Link8')]
    meshes = []
    for body in fingers:
        parts = []
        for g in range(model.ngeom):
            if int(model.geom_bodyid[g]) != body or not (model.geom_contype[g] or model.geom_conaffinity[g]):
                continue
            need(model.geom_type[g] == mj.mjtGeom.mjGEOM_MESH,'OBS_FINGER_EXPECTED_MESH')
            j = int(model.geom_dataid[g])
            a, n = int(model.mesh_vertadr[j]), int(model.mesh_vertnum[j])
            parts.append((g,model.mesh_vert[a:a+n].copy()))
        need(parts,'OBS_FINGER_MESH_MISSING')
        meshes.append(parts)
    aperture = CadAperture(mj,np,model,palm,fingers,meshes,data)
    ids = [('diagnostic_target',find(G,'target_obb')),('observed_support',find(G,'fixed_base_mount_geom')),
           ('carton_work_support',find(G,'carton_work_support_geom'))]
    cur_step = writes = changes = 0

    def world_objects():
        worlds = []
        for name, g in ids:
            transform = np.eye(4)
            transform[:3,:3] = data.geom_xmat[g].reshape(3,3)
            transform[:3,3] = data.geom_xpos[g]
            worlds.append(dict(id=name,type='box',size=crop(2*model.geom_size[g]),transform=crop(transform.ravel())))
        return worlds

    need(world_objects() == source['world_objects'], 'OBS_SCENE_NOT_EXACT_AT_SOURCE')

    def contacts():
        pairs = []
        for i in range(data.ncon):
            ct = data.contact[i]
            first, second = int(model.geom_bodyid[ct.geom1]), int(model.geom_bodyid[ct.geom2])
            f = np.empty(6)
            mj.mj_contactForce(model,data,i,f)
            pairs.append(dict(body1=mj.mj_id2name(model,B,first) or 'world',
                body2=mj.mj_id2name(model,B,second) or 'world',geom1=int(ct.geom1),geom2=int(ct.geom2),
                distance_m=float(ct.dist),position_m=crop(ct.pos),normal_contact_frame=crop(ct.frame[:3]),
                force_torque_contact_frame=crop(f),normal_force_n=float(f[0]),target_support={first,second}=={target,support},
                target_finger=target in (first,second) and any(finger in (first,second) for finger in fingers),
                efc_address=int(ct.efc_address)))
        return pairs


    def identity():
        return dict(run_id=run_id,source_group_id=source['source_group_id'],model_sha256=COLLISION_MODEL,state_spec=int(spec),
            source_step=STEP+cur_step,simulated_seconds=float(data.time),simulation_time_s=float(data.time),step=cur_step,
            monotonic_ns=time.monotonic_ns(),camera_world_pos_m=crop(data.cam_xpos[camera]),phase=phases[cur_step])
    def named(a):return dict(zip(NAMES,crop(a)))
    class RefRows:
        def __getitem__(self,index):return {'phase':phases[index],'step':index,'arm_position_rad':packet[index,:6].tolist()}
    samples=RefRows()
    def row(reference_index, previous=None, duration=None):
        expected = packet[reference_index]
        c['targets'] = expected
        x = _row(c,data,contacts(),roles,up,lambda: aperture.measure(data),baseline,original,cur_step)
        cap.annotate(x,data)
        # The inherited guard compares actual control to the current *admitted* packet.
        # Mocap, force and drift baselines remain the original restored data.
        current = dict(baseline, ctrl=expected, targets=expected)
        error = _check_platform(c,data,x,duration,previous,current,original,motion_contact_failure)
        error = error or cap.static_failure(x,data,support_required=True)
        if not error and (not b64_equal(np,data.ctrl,expected) or
                          not b64_equal(np,data.ctrl[-2:],source_ctrl[-2:])):
            error = 'OBS_SCHEDULE_OR_FINGER_REFERENCE_MISMATCH'
        if not error and not feedback_legal(np,data.qpos[qa],qbounds):
            error = 'OBS_OBSERVED_MECHANICAL_RANGE'
        if not error and (x['position_displacement_m'] > SUPPORT['travel_m'] or
                x['orientation_displacement_rad'] > SUPPORT['orientation_rad'] or
                abs(float(data.xpos[target,2]-nom[2])) > cap.limits['vertical_m'] or
                angle(np,nomq,data.xquat[target]) > cap.limits['orientation_rad']):
            error = 'OBS_TARGET_SETTLED_DRIFT_GUARD'
        target_touch = any('diagnostic_target' in (k['body1'], k['body2']) and
                           k['body1'] != k['body2'] and not k['target_support'] for k in x['all_pairs'])
        if not error and target_touch:
            error = 'OBS_NONCONTACT_TARGET_TOUCHED'
        delta = data.qpos[qa]-expected
        names = identity()
        x['support_guard_stage'] = x.pop('stage')
        x.update(names,stage=names['phase'],qpos=crop(data.qpos),qvel=crop(data.qvel),ctrl=crop(data.ctrl),
            robot_named_qpos=named(data.qpos[qa]),robot_named_qvel=named(data.qvel[va]),
            applied_reference_index=reference_index,applied_reference=samples[reference_index],
            current_control_reference=named(expected),tracking_error=named(delta),
            arm_tracking_error_rad=float(np.max(np.abs(delta[:6]))),
            finger_tracking_error_m=float(np.max(np.abs(delta[6:]))),
            mimic_residual_m=float(data.qpos[qa[-2]]+data.qpos[qa[-1]]),
            actual_robot_target_contact=target_touch,guard_failure=error,runtime_guard_status='STOP' if error else 'PASS',
            ctrl_writer_calls=writes,ctrl_value_change_calls=changes)
        return x

    stop_check()
    first = row(0)
    need(first['active_support'] and not first['guard_failure'], 'OBS_ACTUAL_START_GUARD_REJECTED')
    for field in ('target_pos_m','target_quaternion_wxyz','support_penetration_m'):
        need(first[field] == old_terminal[field], 'OBS_PARENT_FEEDBACK_MISMATCH:'+field)
    need(abs(first['opening_m']-old_terminal['opening_m']) < 1e-14, 'OBS_PARENT_APERTURE_MISMATCH')

    need(all(command_legal(np,q,bounds) for q in packet),'OBSPOSE_COMMAND_LIMITS')
    write_new(out/'original_start_guard.json',{'source':str(locked('source')),'support_active':first['active_support'],
        'support_force_up_n':first['support_force_up_n'],'actual_start_reconstruction':restore_receipt,
        'fixed_fixture':fixed,'qpos':first['qpos'],'opening_m':first['opening_m'],'snapshot_step':STEP,
        'model_sha256':COLLISION_MODEL,'packet_sha256':sha256_file(locked('packet'))})
    from wrist_capture import WristCapture
    from formal_observation import FormalObservation
    sensor=observer=None
    stop_reason='initialisation'
    pose_parent=model_path.parents[2]
    try:
        # Initialise the exact original renderer also on the zero-step preflight.
        sensor=WristCapture(pose_parent,out/'vision',run_id,model_path,mj,np)
        if preflight:
            write_new(out/'preflight.json',{'status':'PASS','steps':0,'renders':0,'takes':0,'source_step':STEP,
                'original_static_guard':True,'canonical_modules':{'np':np.__version__,'mj':mj.__version__},
                'planned_exposure_steps':exposure_steps,'packet_rows':len(packet),'clock_s':float(data.time)})
            return 0
        need(read('preflight_pass')['status']=='PASS' and read('preflight_isolation')['passed'],'OBSPOSE_PREFLIGHT_MISSING')
        token=read('token')
        need(token['run_id']==run_id and token['packet_sha256']==cfg['packet_sha256'] and
            token['source_group_id']==source['source_group_id'],'OBSPOSE_ONCE_TOKEN')
        write_new(out/'worker_dispatch_once.json',dict(run_id=run_id,monotonic_ns=time.monotonic_ns(),packet_sha256=cfg['packet_sha256']))
        observer=FormalObservation(pose_parent,out,run_id)
        stop_reason='executing registered two holds'
        windows=deque(maxlen=STILL['samples']); last_progress=time.monotonic();frames=[]
        with (out/'physics_trace.jsonl').open('x',encoding='utf-8') as f:
            def emit(value):
                f.write(json.dumps(value,allow_nan=False,separators=(',',':'))+'\n')
            emit(first)
            for k in range(1,len(packet)):
                stop_check()
                need(time.monotonic()-last_progress<=design['progress_watchdog_s'],'OBS_PROGRESS_WATCHDOG')
                prior=float(data.time);before_q=data.qpos.copy();before_v=data.qvel.copy()
                expected=packet[k];previous_ctrl=data.ctrl.copy()
                write_reference(owner,model,data,jid,aid,expected);writes+=1
                need(b64_equal(np,data.ctrl,expected) and b64_equal(np,before_q,data.qpos) and
                    b64_equal(np,before_v,data.qvel) and data.time==prior,'OBS_POSTWRITE_INVARIANT')
                changes+=int(not b64_equal(np,previous_ctrl,data.ctrl))
                stop_check(); t0=time.monotonic();step_engine(mj,model,data);wall=time.monotonic()-t0
                cur_step+=1;last_progress=time.monotonic()
                need(_finite(data,np),'MUJOCO_NONFINITE_OBSERVATION')
                warnings=owner._numerical_instability_events(data);mj.mj_forward(model,data)
                need(_finite(data,np),'MUJOCO_NONFINITE_OBSERVATION')
                state=row(k,prior,wall)
                if warnings and not state['guard_failure']:
                    state['guard_failure']='MUJOCO_NUMERICAL_INSTABILITY';state['runtime_guard_status']='STOP'
                state['mj_step_wall_s']=wall
                emit(state)
                need(not state['guard_failure'],state['guard_failure'])
                stop_check()
                windows.append((phases[k],state['robot_qpos'],state['robot_qvel'],state['linear_speed_m_s'],state['angular_speed_rad_s'],state['active_support']))
                if k not in exposure_steps:continue
                tag=exposure_steps[k]; q=np.asarray([s[1] for s in windows]); v=np.asarray([s[2] for s in windows])
                steady=(len(windows)==STILL['samples'] and all(s[0]=='hold_'+tag and s[5] and
                    s[3]<=SUPPORT['target_stationary_linear_m_s'] and s[4]<=SUPPORT['target_stationary_angular_rad_s'] for s in windows)
                    and np.abs(v[:,:6]).max()<=STILL['arm_speed_rad_s'] and np.abs(v[:,6:]).max()<=STILL['finger_speed_m_s']
                    and np.ptp(q[:,:6],axis=0).max()<=STILL['arm_window_drift_rad'] and np.ptp(q[:,6:],axis=0).max()<=STILL['finger_window_drift_m'])
                need(steady,'OBSPOSE_SHUTTER_HOLD_NOT_STATIONARY')
                before=integration_state(); record=sensor.capture(before,float(data.time),STEP+k,tag,len(frames))
                frames.append(record)
                observer.receive(record,out/'vision')
                need(b64_equal(np,before,integration_state()),'OBS_ACQUISITION_ALTERED_WORKER_STATE')
                f.flush();stop_check()
        need(len(frames)==10 and len(observer.rows)==10,'OBSPOSE_TEN_EXPOSURES_REQUIRED')
        stop_reason='completed registered two static holds'
        observer.close(stop_reason)
        sensor.close()
        write_new(out/'trial_receipt.json',dict(status='COMPLETED',source_group=source['source_group_id'],frames=len(frames),mj_step=cur_step,
            ctrl_writes=writes,sim_time=float(data.time),stop_reason='completed registered two static holds',monotonic_ns=time.monotonic_ns()))
        return 0
    except Exception as exc:
        stop_reason=str(exc)
        write_new(out/'trial_receipt.json',dict(status='ABORTED',mj_step=cur_step,ctrl_writes=writes,sim_time=float(data.time),
            error=str(exc),traceback=traceback.format_exc(),formal=not preflight))
        raise
    finally:
        try:
            if observer is not None:observer.close(stop_reason)
        finally:
            if sensor is not None:sensor.close()
