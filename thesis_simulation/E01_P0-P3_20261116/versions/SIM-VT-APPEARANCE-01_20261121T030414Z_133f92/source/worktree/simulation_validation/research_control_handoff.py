"""Frozen carton continuation through the original source1562 worker.

Only the worker's callbacks can write the servo references or advance time.
Post-settle qualification, runtime protection and sampled FCL use separate receipts.
"""
import argparse
import csv
import json
import math
import os
import re
import time
from collections import deque
from pathlib import Path

NAMES=tuple(f'Joint{i}' for i in range(1,7))+('left_finger','right_finger')
COLLISION_MODEL='f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
RUN='SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical'
GROUP='SIM-VT-SETTLE-03_20261119T161332Z_970a5b_constant_ref'
STEP=128
T=.25600000000000017
BUDGET=dict(dt_s=.002,max_steps=1000,midpoint_step=500,wall_limit_s=45.,
            step_wall_limit_s=2.,progress_watchdog_s=5.)
STILL=dict(duration_s=.2,samples=101,arm_speed_rad_s=.01,arm_window_drift_rad=.002,
           finger_speed_m_s=.00025,finger_window_drift_m=.00005)
SUPPORT=dict(travel_m=.00025,orientation_rad=.006060058168834897,
             target_stationary_linear_m_s=.00125,target_stationary_angular_rad_s=.03030029084417448)
GUARD_LIMITS=dict(max_arm_speed_rad_s=1.,max_arm_error_rad=.05,max_finger_error_m=.001,
                  max_mimic_residual_m=.0005,max_aperture_m=.05,limit_numeric_tolerance=1e-9)
SOURCE_SNAPSHOT='842f4a92b8be32bf86d3b13a89c1d37fd0b4742e0a0ba429d48b5a97977a090f'
HISTORICAL_FIXTURE='fdbcce44300b443f5b23293dc5218bf2914850c80388d558842f826b4752c9eb'


def need(ok, code):
    if not ok:
        raise ValueError(code)


def b64_equal(np, a, b):
    a=np.asarray(a,dtype=np.float64); b=np.asarray(b,dtype=np.float64)
    return a.shape==b.shape and a.tobytes()==b.tobytes()


def command_legal(np, values, bounds):
    return (values.shape==(8,) and bounds.shape==(8,2)
            and np.isfinite(values).all()
            and bool(np.all(values>=bounds[:,0]) and np.all(values<=bounds[:,1])))


def feedback_legal(np, values, bounds):
    return command_legal(np,values,bounds)


def crop(n):
    return [float(x) for x in n]


def args_parser(argv):
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('--research-control-handoff',type=Path,required=True)
    p.add_argument('--handoff-run-id',required=True)
    p.add_argument('--research-control-handoff-check-only',action='store_true')
    a=p.parse_args(argv)
    need(re.fullmatch(r'[A-Za-z0-9_.-]{1,160}',a.handoff_run_id) is not None,'HOLD_RUN_ID_INVALID')
    return a


def run(argv,*,step_engine,write_reference,check_stop_deadline):
    from .evidence import reference, sha256_file, write_new
    from .a_dynamic_model import load_engine
    from .cad_aperture import CadAperture
    from .research_carton_characterization import Capture,angle
    from .research_carton_settling import _audit_pair,_row,_finite,_check_platform
    from .research_fixed_fixture import validate_static_geometry
    from .trajectory_component import motion_contact_failure

    opts=args_parser(argv); cfgfile=opts.research_control_handoff.resolve(strict=True)
    root=cfgfile.parent.parent
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True)
    need(os.environ.get('INTEGRATED_SANDBOX')=='1' and root in output.parents and cfgfile.parent==root/'configs',
         'HOLD_REQUIRES_ORIGINAL_ISOLATION_AND_NEW_VERSION')
    started=time.monotonic(); deadline=started+BUDGET['wall_limit_s']
    run_id=opts.handoff_run_id
    cur_step=writes=changes=0
    p=json.loads(cfgfile.read_bytes())
    need(p['kind']=='source1562_post_settle_fixed_reference_hold' and
         p['source_group_id']==GROUP and p['continuation_of']==RUN and
         p['source_step']==STEP and p['initial_simulation_time_s']==T and
         p['budget']==BUDGET and p['stationarity']==STILL and p['target_continuation']==SUPPORT and
         p.get('motion_authority') is False and p.get('hardware_connected') is False,
         'HOLD_POLICY_SCOPE_CHANGED')
    need(opts.research_control_handoff_check_only or p['preflight']['required'] is True,'HOLD_PRECHECK_REQUIRED')
    if not opts.research_control_handoff_check_only:
        pre=p['preflight']['result'].split('/')
        need(len(pre)==3 and pre[0]=='raw' and root in (root/p['preflight']['result']).resolve().parents,
             'HOLD_PRECHECK_PATH_INVALID')
        pp=root/p['preflight']['result']
        preflight=json.loads(pp.read_bytes())
        iso=json.loads((pp.parent/'isolation_result.json').read_bytes())
        need(preflight['status']=='CONTROL_HANDOFF_PREFLIGHT_PASS' and preflight['policy']['sha256']==sha256_file(cfgfile)
             and preflight['new_mj_steps']==preflight['ctrl_write_calls']==preflight['fcl_query_count']==0
             and iso['passed'] and iso['sandbox']['private_namespace_verified'] and
             not iso['seccomp']['network_syscalls_permitted'] and not (iso['boundary_attempts'] or iso['source_changed']),
             'HOLD_PRECHECK_FAILED')

    def ck(ref):
        name=Path(ref['path'])
        need(not name.is_absolute() and '..' not in name.parts,'HOLD_NONLOCAL_INPUT')
        path=(root/name).resolve(strict=True)
        need(root in path.parents and sha256_file(path)==ref['sha256'],'HOLD_INPUT_HASH_MISMATCH:'+str(name))
        return path
    model_path=ck(p['model']); state_path=ck(p['source_snapshot']); restored_path=ck(p['source_reconstruction'])
    fixture_path=ck(p['historical_fixture']); geometry_path=ck(p['carton_geometry_profile'])
    initial_path=ck(p['source_initial_configuration']); old_guards_path=ck(p['settling_policy'])
    fcl_old_path=ck(p['source_native_fcl']); fcl_cfg=ck(p['fcl_config'])
    need(p['model']['sha256']==COLLISION_MODEL and p['source_snapshot']['sha256']==SOURCE_SNAPSHOT
         and p['historical_fixture']['sha256']==HISTORICAL_FIXTURE,'HOLD_UNBOUND_PARENT_IDENTITY')
    import xml.etree.ElementTree as ET
    asset_names={n.attrib['file'] for n in ET.parse(model_path).findall('.//*[@file]')}
    need(asset_names=={ck(a).name for a in p['model_assets']},'HOLD_MODEL_ASSET_SET_MISMATCH')
    s=json.loads(state_path.read_bytes()); r=json.loads(restored_path.read_bytes())
    f=json.loads(fixture_path.read_bytes()); o=json.loads(old_guards_path.read_bytes())
    prior=json.loads(fcl_old_path.read_bytes()); init=json.loads(initial_path.read_bytes())
    need(s['source_run_id']==r['source_run_id']==RUN and s['source_step']==r['source_step']==STEP and
         s['source_group_id']==GROUP and s['source_simulated_seconds']==T and
         s['model_sha256']==r['model_sha256']==COLLISION_MODEL and r['source_time_preserved']==T and
         r['snapshot']['sha256']==SOURCE_SNAPSHOT and r['status']=='POST_SETTLE_REVALIDATION_PASS' and
         r['full_integration_vector_exact_after_import'] and s['passed'],
         'HOLD_SOURCE_RESTORE_IDENTITY')
    need(s['window']['sample_boundaries']==101 and abs(s['window']['duration_s']-.2)<1e-12 and
         f['model']['sha256']==COLLISION_MODEL and f['allowed_pair']==['base_link','observed_support'] and
         f['scope']=='synthetic_simulation_only' and not f['real_installation_calibrated'],
         'HOLD_SOURCE_SUPPORT_OR_FIXTURE_IDENTITY')
    need(prior['status']=='SAME_STATE_NATIVE_FCL_PASS' and not prior['motion_authority'] and
         prior['source_run_id']==RUN and prior['step']==STEP and prior['sim_time_s']==T and
         prior['collision_query_count']==1 and prior['representation']=='measured_camera_triangle_mesh',
         'HOLD_SOURCE_FCL_EVIDENCE_INVALID')
    need(o['model']['sha256']==COLLISION_MODEL and o['robot_limits']==GUARD_LIMITS and o['dt_s']==.002 and
         o['individual_step_wall_limit_s']==BUDGET['step_wall_limit_s'] and o['inherited_progress_watchdog_s']==BUDGET['progress_watchdog_s'],
         'HOLD_ARCHIVED_RUNTIME_GUARD_CHANGED')

    mj,np,engine=load_engine()
    m=mj.MjModel.from_xml_path(str(model_path)); d=mj.MjData(m)
    spec=mj.mjtState.mjSTATE_INTEGRATION
    need((m.nq,m.nv,m.nu,m.nmocap)==(15,14,8,1)
         and m.opt.timestep==.002 and m.opt.integrator==mj.mjtIntegrator.mjINT_IMPLICITFAST
         and int(spec)==s['state_spec']==8191 and mj.mj_stateSize(m,spec)==146,
         'HOLD_FROZEN_COMPILED_MODEL_MISMATCH')
    def obj(kind,name):
        i=mj.mj_name2id(m,kind,name); need(i>=0,'HOLD_REQUIRED_MODEL_NAME:'+name); return i
    B=mj.mjtObj.mjOBJ_BODY; J=mj.mjtObj.mjOBJ_JOINT; A=mj.mjtObj.mjOBJ_ACTUATOR; G=mj.mjtObj.mjOBJ_GEOM
    target=obj(B,'diagnostic_target'); support=obj(B,'detected_support'); palm=obj(B,'Link6')
    jid=[obj(J,n) for n in NAMES]; aid=[obj(A,n+'_act') for n in NAMES]
    qa=m.jnt_qposadr[jid]; va=m.jnt_dofadr[jid]
    need(len(set(jid))==len(set(aid))==8 and all(int(m.actuator_trnid[a,0])==j for j,a in zip(jid,aid)) and
         all(m.actuator_ctrllimited[a] and m.actuator_forcelimited[a] for a in aid) and
         all(m.jnt_limited[i] and m.jnt_type[i]==(mj.mjtJoint.mjJNT_HINGE if k<6 else mj.mjtJoint.mjJNT_SLIDE)
             for k,i in enumerate(jid)), 'HOLD_COMMAND_OWNER_MAPPING_INVALID')
    source=np.asarray(s['state'],dtype=np.float64)
    need(source.shape==(146,) and np.isfinite(source).all(),'HOLD_SNAPSHOT_VECTOR_INVALID')
    def read_state(data):
        a=np.empty(146,dtype=np.float64); mj.mj_getState(m,data,a,spec); return a
    mj.mj_setState(m,d,source,spec)  # sole dynamic-state restoration write
    mid_import=read_state(d)
    need(b64_equal(np,source,mid_import) and d.time==T and
         all(b64_equal(np,getattr(d,k),s[k]) for k in ('qpos','qvel','ctrl')) and
         not np.any(d.qfrc_applied) and not np.any(d.xfrc_applied),'HOLD_EXACT_RESTORE_MISMATCH')
    mj.mj_forward(m,d)
    need(b64_equal(np,source,read_state(d)) and d.time==T and _finite(d,np) and not any(w.number for w in d.warning),
         'HOLD_POST_FORWARD_PERSISTENT_STATE_MISMATCH')
    source_ctrl=d.ctrl.copy(); targets=source_ctrl[aid].copy()
    source_ctrl.flags.writeable=False; targets.flags.writeable=False
    bounds=m.actuator_ctrlrange[aid]; qbounds=m.jnt_range[jid]
    need(command_legal(np,targets,bounds) and targets[-2]==-.025 and targets[-1]==.025 and
         feedback_legal(np,d.qpos[qa],qbounds), 'HOLD_ACTUAL_OR_REFERENCE_OUT_OF_RANGE')
    backend=engine.MujocoDigitalTwinBackend(ros_sync_joint_states=False); backend._mujoco=mj
    c=dict(mj=mj,np=np,model=m,backend=backend,joints=jid,actuators=aid,targets=targets,
        target_id=target,spec=spec,manifest={'model_sha256':COLLISION_MODEL},research_fixed_fixture=f)
    # The expired fixture is solely indexed geometry provenance. No contract
    # in historical input is installed or renewed by this MuJoCo continuation.
    fixed=validate_static_geometry(c,d)
    need(fixed==r['fixture_geometry'],'HOLD_ACTUAL_FIXTURE_GEOMETRY_MISMATCH')
    roles=_audit_pair(c,d)
    up=-m.opt.gravity/np.linalg.norm(m.opt.gravity)
    init_pos=d.xpos[target].copy(); init_rot=d.xquat[target].copy()
    baseline=dict(pos=init_pos,quat=init_rot,ctrl=source_ctrl,targets=targets,
                  mocap_pos=d.mocap_pos.copy(),mocap_quat=d.mocap_quat.copy())
    cap=Capture(c,d,roles,o,geometry_path)
    # Preserve both prior contact penetration/applicability and finite
    # worktop geometry with a new displacement origin at the real endpoint.
    cap.established=True
    nom=np.asarray(init['private_object_position_m'],float)
    nomq=np.asarray(init['private_object_quaternion_wxyz'],float)
    need(nom.shape==(3,) and nomq.shape==(4,),'HOLD_NOMINAL_GEOMETRY_INVALID')
    nominal_vertical_limit=cap.limits['vertical_m']
    joint_initial=d.qpos[qa].copy()
    f_joint=obj(J,'diagnostic_target_free'); tq=int(m.jnt_qposadr[f_joint]); tv=int(m.jnt_dofadr[f_joint])
    fingers=[obj(B,'Link7'),obj(B,'Link8')]
    meshes=[]
    for b in fingers:
        parts=[]
        for g in range(m.ngeom):
            if int(m.geom_bodyid[g])!=b or not (m.geom_contype[g] or m.geom_conaffinity[g]):continue
            need(m.geom_type[g]==mj.mjtGeom.mjGEOM_MESH,'HOLD_EXPECTED_FINGER_MESH')
            j=int(m.geom_dataid[g]); a=int(m.mesh_vertadr[j]); n=int(m.mesh_vertnum[j])
            parts.append((g,m.mesh_vert[a:a+n].copy()))
        need(parts,'HOLD_EXPECTED_FINGER_MESH'); meshes.append(parts)
    cache=CadAperture(mj,np,m,palm,fingers,meshes,d)
    def aperture():return cache.measure(d)
    def contacts():
        ls=[]
        for i in range(d.ncon):
            ct=d.contact[i]; first=int(m.geom_bodyid[ct.geom1]);second=int(m.geom_bodyid[ct.geom2])
            force=np.empty(6);mj.mj_contactForce(m,d,i,force)
            ls.append(dict(body1=mj.mj_id2name(m,B,first) or 'world',body2=mj.mj_id2name(m,B,second) or 'world',
                geom1=int(ct.geom1),geom2=int(ct.geom2),distance_m=float(ct.dist),position_m=crop(ct.pos),
                normal_contact_frame=crop(ct.frame[:3]),force_torque_contact_frame=crop(force),normal_force_n=float(force[0]),
                target_support={first,second}=={target,support},
                target_finger=target in (first,second) and any(x in (first,second) for x in fingers)))
        return ls
    world_ids=[('diagnostic_target','target_obb'),('observed_support','fixed_base_mount_geom'),
               ('carton_work_support','carton_work_support_geom')]
    def world_objects():
        out=[]
        for id,n in world_ids:
            g=obj(G,n); Tm=np.eye(4)
            Tm[:3,:3]=d.geom_xmat[g].reshape(3,3); Tm[:3,3]=d.geom_xpos[g]
            out.append(dict(id=id,type='box',size=crop(2*m.geom_size[g]),transform=crop(Tm.ravel())))
        return out
    def named(v):return dict(zip(NAMES,crop(v)))
    def identity():
        return dict(run_id=run_id,source_run_id=RUN,source_group_id=GROUP,continuation_of=RUN,
            is_independent_source_group=False,model_sha256=COLLISION_MODEL,state_spec=int(spec),
            step=cur_step,source_step=STEP+cur_step,simulated_seconds=float(d.time),simulation_time_s=float(d.time),
            elapsed_simulation_s=float(d.time)-T,source_time_s=T,monotonic_ns=time.monotonic_ns())
    def snap():
        return dict(state=crop(read_state(d)), qpos=crop(d.qpos),qvel=crop(d.qvel),ctrl=crop(d.ctrl),act=crop(d.act),
            robot_named_qpos=named(d.qpos[qa]),robot_named_qvel=named(d.qvel[va]),world_objects=world_objects(),
            carton_free_qpos=crop(d.qpos[tq:tq+7]),carton_free_qvel=crop(d.qvel[tv:tv+6]),**identity())
    def row(previous=None,duration=None):
        x=_row(c,d,contacts(),roles,up,aperture,baseline,o,cur_step)
        cap.annotate(x,d)
        old_error=_check_platform(c,d,x,duration,previous,baseline,o,motion_contact_failure)
        error=old_error or cap.static_failure(x,d,support_required=True)
        if not error and (not command_legal(np,d.ctrl[aid],bounds) or not b64_equal(np,d.ctrl,source_ctrl)):
            error='HOLD_CONTROL_CONTINUITY_VIOLATION'
        if not error and not feedback_legal(np,d.qpos[qa],qbounds):
            error='HOLD_OBSERVED_MECHANICAL_RANGE'
        if not error and (x['position_displacement_m']>SUPPORT['travel_m']
                or x['orientation_displacement_rad']>SUPPORT['orientation_rad']
                or abs(float(d.xpos[target,2]-nom[2]))>nominal_vertical_limit
                or angle(np,nomq,d.xquat[target])>cap.limits['orientation_rad']):
            error='HOLD_TARGET_SETTLED_DRIFT_GUARD'
        speed=np.abs(d.qvel[va]); tr=d.qpos[qa]-targets
        target_static=(x['linear_speed_m_s']<=SUPPORT['target_stationary_linear_m_s'] and
                       x['angular_speed_rad_s']<=SUPPORT['target_stationary_angular_rad_s'])
        x.update(identity(),qpos=crop(d.qpos),qvel=crop(d.qvel),ctrl=crop(d.ctrl),
                 robot_named_qpos=named(d.qpos[qa]),robot_named_qvel=named(d.qvel[va]),
                 current_control_reference=named(targets),tracking_error=named(tr),
                 joint_position_drift=named(d.qpos[qa]-joint_initial),
                 arm_tracking_error_rad=float(np.max(np.abs(tr[:6]))),
                 finger_tracking_error_m=float(np.max(np.abs(tr[6:]))),
                 arm_speed_rad_s=float(np.max(speed[:6])),
                 finger_speed_m_s=float(np.max(speed[6:])),
                 mimic_residual_m=float(d.qpos[qa[-2]]+d.qpos[qa[-1]]),guard_failure=error,
                 following_reference_checks_clear=not error,
                 low_arm_speed=bool(np.max(speed[:6])<=STILL['arm_speed_rad_s']),
                 low_finger_speed=bool(np.max(speed[6:])<=STILL['finger_speed_m_s']),
                 target_stationary_speed=bool(target_static),
                 raw_target_qpos=crop(d.qpos[tq:tq+7]),raw_target_qvel=crop(d.qvel[tv:tv+6]),
                 ctrl_writer_calls=writes,ctrl_value_change_calls=changes,
                 runtime_guard_status='PASS' if not error else 'STOP')
        return x
    start=row()
    legacy=r['recomputed']
    for a in ('target_pos_m','target_quaternion_wxyz','robot_qpos','robot_qvel','support_force_up_n','support_penetration_m'):
        need(start[a]==legacy[a],'HOLD_RECOMPUTED_PARENT_FIELD_MISMATCH:'+a)
    need(abs(start['opening_m']-legacy['opening_m'])<1e-14 and not start['guard_failure'] and start['active_support'],
         'HOLD_RECOVERED_STATE_GUARDS_REJECT')
    actual_world={x['id']:x for x in world_objects()}
    need(actual_world['diagnostic_target']==r['native_projection']['diagnostic_target'],
         'HOLD_TARGET_4X4_MISMATCH')
    need(prior['source_target_world_center_m']==start['target_pos_m'],'HOLD_PRIOR_FCL_TARGET_MISMATCH')
    static_cfg=dict(policy=reference(cfgfile),model=reference(model_path),source_state=reference(state_path),
        original_fixture_reference=reference(fixture_path),original_fixture_applied=False,
        no_production_queue=True,source_group_id=GROUP,continuation_of=RUN,run_id=run_id,
        compiled_state_dim=146,restoration_storage='single mj_setState with source clock/ctrl; zero backend writes before run',
        recovered_full_state_bit_exact=True,postforward_full_state_bit_exact=True,clock_kept_s=T,
        new_mj_steps=0,ctrl_write_calls=0,ctrl_values_changed=0,fcl_query_count=0,dispatched_actions=0,
        runtime_commands_would_use='original a_physics_worker checkpoint callback invokes original _command_arm_joint_positions; immutable 8-value owner',
        checked_nominal_thresholds=BUDGET,diagnostics=STILL,stage='POST_SETTLE_HOLD',motion_authority=False)
    reconcile=[]
    for i,n in enumerate(NAMES):
        reconcile.append(dict(joint=n,joint_id=int(jid[i]),actuator_id=int(aid[i]),qpos_address=int(qa[i]),qvel_address=int(va[i]),
            unit='rad' if i<6 else 'm',velocity_unit='rad/s' if i<6 else 'm/s',
            qpos=float(d.qpos[qa[i]]),qvel=float(d.qvel[va[i]]),ctrl=float(targets[i]),
            actual_minus_reference=float(d.qpos[qa[i]]-targets[i]),
            mechanical_min=float(qbounds[i,0]),mechanical_max=float(qbounds[i,1]),
            command_min=float(bounds[i,0]),command_max=float(bounds[i,1]),ctrl_legal=True,actual_mechanical_state_legal=True))
    with (output/'state_reference_reconciliation.csv').open('x',encoding='utf-8',newline='') as h:
        w=csv.DictWriter(h,fieldnames=list(reconcile[0]));w.writeheader();w.writerows(reconcile)
    write_new(output/'interface_receipt.json',dict(status='PASS',**static_cfg))
    start_path=output/'start_snapshot.json'; write_new(start_path,snap())
    if opts.research_control_handoff_check_only:
        write_new(output/'hold_preflight.json',dict(status='CONTROL_HANDOFF_PREFLIGHT_PASS',real_mj_step_calls=0,**static_cfg))
        return 0

    from .handoff_fcl import HandoffFCL
    query=HandoffFCL(fcl_cfg,output,run_id,RUN)
    fk_log=[]
    checkpoint_index={}
    def checkpoint(label, file, *, existing=False):
        if not existing:write_new(file,snap())
        checkpoint_index[label]=reference(file)
        check_stop_deadline(output,run_id,deadline)
        value=query.check(label,STEP+cur_step,float(d.time),file,named(d.qpos[qa]),world_objects(),deadline)
        fk_log.append(dict(label=label,step=cur_step,source_step=STEP+cur_step,simulation_time_s=float(d.time),record=value))
        need(value['status']=='PASS','HOLD_NATIVE_FCL_REJECTED:'+value['status'])
        check_stop_deadline(output,run_id,deadline)
    samples=deque(maxlen=STILL['samples'])
    last_verified=snap()
    last_row=start
    def stationary(x):
        speed_ok=x['low_arm_speed'] and x['low_finger_speed'] and x['target_stationary_speed']
        if speed_ok and not x['guard_failure']:
            samples.append((cur_step,float(d.time),d.qpos[qa].copy()))
        else:
            samples.clear()
        if samples:
            q=np.asarray([row[2] for row in samples]); drift=q.max(axis=0)-q.min(axis=0)
            span=samples[-1][1]-samples[0][1]
        else:
            drift=np.zeros(8); span=0.
        qualified=(len(samples)==STILL['samples'] and abs(span-.2)<1e-12 and samples[-1][0]-samples[0][0]==100
            and np.max(drift[:6])<=STILL['arm_window_drift_rad'] and np.max(drift[6:])<=STILL['finger_window_drift_m'])
        x.update(whole_robot_stationary=bool(qualified),stationary_streak=len(samples),stable_streak=len(samples),
                 stationary_window_s=span,stationary_window_step_start=samples[0][0] if samples else None,
                 arm_window_drift_rad=float(np.max(drift[:6])),finger_window_drift_m=float(np.max(drift[6:])),
                 joint_window_drift=named(drift),stable_sample=bool(speed_ok and not x['guard_failure']))
        return bool(qualified)
    def log(trace,x):
        trace.write(json.dumps(x,separators=(',',':'),allow_nan=False)+'\n')
        trace.flush()
    result='HOLD_NOT_STATIONARY_WITHIN_BUDGET'; stop=None
    stationary(start)
    with (output/'trajectory.jsonl').open('x',encoding='utf-8',buffering=1) as trace:
        log(trace,start)
        try:
            checkpoint('start',start_path,existing=True)
            progress=time.monotonic()
            while cur_step<BUDGET['max_steps']:
                check_stop_deadline(output,run_id,deadline)
                if time.monotonic()-progress>BUDGET['progress_watchdog_s']:raise RuntimeError('PHYSICAL_PROGRESS_WATCHDOG')
                q0=d.qpos.copy();v0=d.qvel.copy();time0=float(d.time)
                ctrl0=d.ctrl.copy()
                need(command_legal(np,targets,bounds) and b64_equal(np,ctrl0,source_ctrl),'HOLD_CTRL_CHANGED_BEFORE_WRITE')
                writes+=1
                write_reference(backend,m,d,jid,aid,targets)
                changes+=int(not b64_equal(np,ctrl0,d.ctrl))
                need(b64_equal(np,q0,d.qpos) and b64_equal(np,v0,d.qvel) and d.time==time0,
                     'CONTROLLER_REWROTE_DYNAMIC_STATE')
                need(b64_equal(np,d.ctrl,source_ctrl) and command_legal(np,d.ctrl[aid],bounds),
                     'HOLD_CTRL_CHANGED_AFTER_WRITE')
                check_stop_deadline(output,run_id,deadline)
                t0=time.monotonic();step_engine(mj,m,d);elapsed=time.monotonic()-t0;cur_step+=1
                progress=time.monotonic()
                if not _finite(d,np):
                    np.savez(output/'nonfinite_trigger.npz',qpos=d.qpos,qvel=d.qvel,ctrl=d.ctrl,qacc=d.qacc,
                             completed_mj_steps=cur_step)
                    raise RuntimeError('NONFINITE_STATE')
                warnings=backend._numerical_instability_events(d)
                mj.mj_forward(m,d)
                if not _finite(d,np):
                    np.savez(output/'nonfinite_trigger.npz',qpos=d.qpos,qvel=d.qvel,ctrl=d.ctrl,qacc=d.qacc,
                             completed_mj_steps=cur_step)
                    raise RuntimeError('NONFINITE_STATE')
                x=row(time0,elapsed)
                if warnings and not x['guard_failure']:
                    x['guard_failure']='MUJOCO_NUMERICAL_INSTABILITY'
                passed=stationary(x); x['mj_step_wall_s']=elapsed; x['native_warnings_before_forward']=warnings
                log(trace,x); last_row=x
                if x['guard_failure']:raise RuntimeError(x['guard_failure'])
                check_stop_deadline(output,run_id,deadline)
                last_verified=snap()
                if cur_step==BUDGET['midpoint_step']:
                    checkpoint('mid',output/'mid_500_snapshot.json')
                    progress=time.monotonic()
                if passed:
                    result='HOLD_STATIONARY_WINDOW_COMPLETE'
                    break
            if cur_step>0:
                # The adapter recognizes a 500-step end as the same immutable
                # state and reuses the midpoint result without another check.
                checkpoint('end',output/'end_snapshot.json')
        except Exception as exc:
            result='HOLD_GUARD_STOP'
            stop=f'{type(exc).__name__}: {exc}'
            if not (output/'end_snapshot.json').exists() and np.isfinite(read_state(d)).all():
                write_new(output/'end_snapshot.json',snap())
            write_new(output/'last_verified_before_stop.json',last_verified)
    _fcl_status='PASS' if cur_step>0 and ('end' in checkpoint_index) and fk_log and all(z['record']['status']=='PASS' for z in fk_log) and not stop else 'PARTIAL'
    count=len(set(z['source_step'] for z in fk_log if z['record'].get('status')=='PASS'))
    if hasattr(query,'actual_calls'):
        count=query.actual_calls
    now=dict(status=result,termination_reason=stop or result,**identity())
    now.update(physics_steps=cur_step,new_mj_steps=cur_step,real_mj_step_calls=cur_step,ctrl_write_calls=writes,ctrl_values_changed=changes,
        restored_ctrl_once_as_integration_state=True,dispatched_actions=0,planner_invocations=0,
        hardware_connected=False,final_whole_robot_stationary=bool(last_row['whole_robot_stationary']),
        stationary_streak=last_row['stationary_streak'],stationary_window_s=last_row['stationary_window_s'],
        stationary_window_start_step=last_row['stationary_window_step_start'],
        target_active_support_end=last_row['active_support'],first_command_matches_restored=(writes>0 and changes==0),
        collision_and_runtime_guards=_fcl_status, fcl_query_count=count,
        native_checks=fk_log, snapshots=checkpoint_index, runtime_wall_s=time.monotonic()-started,
        fcl_check_coverage='start, step 500 if reached, successful runtime endpoint; discrete checks plus original per-step MuJoCo',
        one_research_hold_attempt=True,execution_authority=False,next_feedback_available='end' in checkpoint_index,
        next_planning_start_qualified=bool(result=='HOLD_STATIONARY_WINDOW_COMPLETE' and _fcl_status=='PASS'),
        nominal_support_fixture=reference(fixture_path),model=reference(model_path), policy=reference(cfgfile),
        terminal_feedback=last_row,trajectory=reference(output/'trajectory.jsonl'))
    write_new(output/'hold_result.json',now)
    return 0 if not stop else 1
