"""Pre-admission gravity settling in the isolated original worker.

The only new stepping scope is fixed-reference preparation. Neither preparation
nor the independent reconstruction checks publish or authorize motion.
"""
import json
import time
from pathlib import Path
from types import SimpleNamespace

from .evidence import checked_path, plain, read_json, reference, write_new


def add_arguments(parser):
    parser.add_argument('--research-carton-settling-policy', type=Path)
    parser.add_argument('--research-carton-settled-initial', type=Path)
    parser.add_argument('--research-carton-characterization-profile', type=Path)
    parser.add_argument('--research-carton-characterization-check-only', action='store_true')


def validate_scope(args):
    settle = args.research_carton_settling_policy
    restore = args.research_carton_settled_initial
    characterize = args.research_carton_characterization_profile
    if (characterize and not (settle or restore)) or (args.research_carton_characterization_check_only and not (characterize and settle)):
        raise ValueError('CHARACTERIZATION_SCOPE_INPUTS_REQUIRED')
    if not settle and not restore:
        return
    if characterize and (args.rounds != 1 or args.opening_m != .05 or any(getattr(args, name, None) for name in (
            'production_graph_config','native_moveit_build','virtual_execution','initial_checkpoint',
            'trajectory_component','motion_stage','world_object','render_session',
            'pipelined_rgbd','process_rgbd','mimic_solver_contrast',
            'render_state_baseline','observation_task_study','complete_task_study','closure_phase_study',
            'closure_phase_qualification','twin_qualification'))):
        raise ValueError('CHARACTERIZATION_FIXED_REFERENCE_AUDIT_ONLY')
    if (bool(settle) == bool(restore) or not args.audit_only or not args.headless
            or not args.research_fixed_fixture_contract or not args.research_carton_scene
            or args.research_carton_admission):
        raise ValueError('SETTLING_REQUIRES_ONE_AUDIT_ONLY_HEADLESS_PHASE_WITHOUT_ADMISSION')


def _policy(args, context, path):
    from . import research_carton_scene
    m = context['model']
    p = json.loads(path.read_text())
    for key in ('model','scene','parent_guard','parent_worker','prior_physical_rejection',
                'FCL_positive_original','prior_infinite_plane_S0'):
        checked_path(p[key])
    if (p['kind']!='original_worker_pre_admission_settling'
            or p['fixture']!=reference(args.research_fixed_fixture_contract)
            or p['initial_scene']!=reference(args.initial_scene)
            or p['parent_guard']!=reference(Path(research_carton_scene.__file__))
            or p['model']['sha256']!=context['manifest']['model_sha256']
            or m.opt.timestep!=p['dt_s'] or p['dt_s']!=.002
            or type(p['max_steps']) is not int or not 0 < p['max_steps'] <= 500
            or not 0 < p['wall_limit_s'] <= 15.
            or p['individual_step_wall_limit_s']!=2.
            or p['inherited_progress_watchdog_s']!=5.
            or p['controller_reference_changes_permitted'] is not False):
        raise ValueError('SETTLING_FROZEN_POLICY_OR_MODEL_MISMATCH')
    return p


def _audit_pair(context, data):
    m, mj = context['model'], context['mj']
    roles = {}
    for name in ('target_obb','carton_work_support_geom'):
        geom = mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,name)
        if geom < 0:
            raise ValueError('SETTLING_REQUIRED_SUPPORT_GEOM_MISSING')
        body = int(m.geom_bodyid[geom])
        roles[name] = dict(geom_id=geom, body_id=body, weld_id=int(m.body_weldid[body]),
            body=mj.mj_id2name(m,mj.mjtObj.mjOBJ_BODY,body),contype=int(m.geom_contype[geom]),
            conaffinity=int(m.geom_conaffinity[geom]), margin=float(m.geom_margin[geom]),
            gap=float(m.geom_gap[geom]), solref=m.geom_solref[geom].tolist(),
            solimp=m.geom_solimp[geom].tolist(), friction=m.geom_friction[geom].tolist())
    t, s = [roles[name] for name in ('target_obb','carton_work_support_geom')]
    if (t['weld_id']==s['weld_id'] or not(t['contype']&s['conaffinity'] or s['contype']&t['conaffinity'])
            or t['body']!='diagnostic_target' or s['body']!='detected_support'):
        raise ValueError('SETTLING_SUPPORT_PAIR_NOT_COLLIDABLE')
    return roles


def _measure(context,data,raw_pairs,roles,up):
    m,np,mj=context['model'],context['np'],context['mj']
    first, second = [roles[name]['geom_id'] for name in ('target_obb','carton_work_support_geom')]
    constraints = {
        int(mj.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS),
        int(mj.mjtConstraint.mjCNSTR_CONTACT_PYRAMIDAL),
        int(mj.mjtConstraint.mjCNSTR_CONTACT_ELLIPTIC),
    }
    support=[]
    for index,pair in enumerate(raw_pairs):
        if {pair['geom1'], pair['geom2']}!={first,second}:
            continue
        address=int(data.contact[index].efc_address)
        active=0<=address<data.nefc and int(data.efc_type[address]) in constraints
        sign=1. if pair['geom1']==second else -1.
        normal=np.asarray(pair['normal_contact_frame'])*sign
        positive=float(normal@up)*max(float(pair['normal_force_n']),0.) if active else 0.
        support.append(dict(pair,efc_address=address,active=bool(active),
            constraint_type=int(data.efc_type[address]) if 0<=address<data.nefc else None,
            position_m=pair['position_m'],normal_world=normal.tolist(),
            support_force_up_n=positive))
    return support


def _finite(data,np):
    return all(np.isfinite(getattr(data,name)).all() for name in ('qpos','qvel','qacc','ctrl','actuator_force'))


def _row(context,data,pairs,roles,up,aperture,initial,policy,step):
    m,np,mj=context['model'],context['np'],context['mj']
    target=context['target_id']
    joint=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,'diagnostic_target_free')
    accel=data.qacc[int(m.jnt_dofadr[joint]):int(m.jnt_dofadr[joint])+3]
    vel=np.empty(6)
    mj.mj_objectVelocity(m,data,mj.mjtObj.mjOBJ_BODY,target,vel,0)
    support=_measure(context,data,pairs,roles,up)
    pos,quat=data.xpos[target],data.xquat[target]
    angle=2.*float(np.arccos(np.clip(abs(float(quat@initial['quat'])),0.,1.)))
    observed_force=sum(s['support_force_up_n'] for s in support if s['active'])
    load=float(m.body_mass[target])*float(np.linalg.norm(m.opt.gravity))
    positive=observed_force>policy['force_upward_min_n'] and any(
        s['active'] and s['distance_m']<=0. and s['support_force_up_n']>0. for s in support)
    return dict(step=step,simulated_seconds=float(data.time),monotonic_ns=time.monotonic_ns(),
                target_pos_m=pos.tolist(),target_quaternion_wxyz=quat.tolist(),
                target_linear_velocity_m_s=vel[3:].tolist(),target_angular_velocity_rad_s=vel[:3].tolist(),
                target_qacc_world_m_s2=accel.tolist(),position_displacement_m=float(np.linalg.norm(pos-initial['pos'])),
                orientation_displacement_rad=angle,linear_speed_m_s=float(np.linalg.norm(vel[3:])),
                angular_speed_rad_s=float(np.linalg.norm(vel[:3])),
                support_contacts=support,active_support=bool(positive),
                support_force_up_n=float(observed_force),model_weight_n=load,
                weight_plus_vertical_accel_n=float(load+m.body_mass[target]*float(accel@up)),
                support_penetration_m=max([max(0.,-s['distance_m']) for s in support] or [0.]),
                constraint_count=int(data.nefc),robot_qpos=data.qpos[m.jnt_qposadr[context['joints']]].tolist(),
                robot_qvel=data.qvel[m.jnt_dofadr[context['joints']]].tolist(),
                actuator_position_reference=data.ctrl.tolist(),opening_m=aperture(),
                actuator_force=data.actuator_force.tolist(),all_pairs=pairs,
                unexpected_pairs=[p for p in pairs if not p['target_support'] and p['body1']!=p['body2']],
                warning_counts=[int(w.number) for w in data.warning])


def _check_platform(context,data,r,duration,previous,initial,policy,motion_contact_failure):
    m,np=context['model'],context['np']
    limits=policy['robot_limits']; eps=limits['limit_numeric_tolerance']
    q=np.asarray(r['robot_qpos']); command=context['targets']
    if any(r['warning_counts']):
        return 'MUJOCO_NUMERICAL_INSTABILITY'
    if previous is not None and abs((r['simulated_seconds']-previous)-policy['dt_s'])>1e-12:
        return 'SIMULATION_CLOCK_RESET'
    if duration is not None and duration>policy['individual_step_wall_limit_s']:
        return 'STEP_WATCHDOG'
    if not 0.<=r['opening_m']<=limits['max_aperture_m']+eps:
        return 'PHYSICAL_APERTURE_LIMIT'
    jlims=m.jnt_range[context['joints']]
    if np.any(q<jlims[:,0]-eps) or np.any(q>jlims[:,1]+eps):
        return 'PHYSICAL_JOINT_LIMIT'
    if np.any(data.actuator_force<m.actuator_forcerange[:,0]-eps) or np.any(data.actuator_force>m.actuator_forcerange[:,1]+eps):
        return 'ACTUATOR_FORCE_LIMIT'
    if (not np.array_equal(initial['mocap_pos'],data.mocap_pos) or not np.array_equal(initial['mocap_quat'],data.mocap_quat)
            or np.any(data.xfrc_applied) or np.any(data.qfrc_applied)):
        return 'FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE'
    if not np.array_equal(initial['ctrl'],data.ctrl) or not np.array_equal(initial['targets'],command):
        return 'SETTLING_FIXED_REFERENCE_CHANGED'
    if max(abs(v) for v in r['robot_qvel'][:6])>limits['max_arm_speed_rad_s']:
        return 'ARM_SPEED_DIVERGENCE'
    if max(abs(q[:6]-command[:6]))>limits['max_arm_error_rad']:
        return 'ARM_TRACKING_ERROR'
    if max(abs(q[6:]-command[6:]))>limits['max_finger_error_m']:
        return 'FINGER_TRACKING_ERROR'
    if abs(q[6]+q[7])>limits['max_mimic_residual_m']:
        return 'FINGER_MIMIC_RESIDUAL'
    collision=motion_contact_failure(r['all_pairs'])
    if collision:
        return collision
    if len(r['support_contacts'])!=sum(bool(p['target_support']) for p in r['all_pairs']):
        return 'SETTLING_SUPPORT_GEOM_IDENTITY_MISMATCH'
    return None


def _check_step(context,data,r,duration,previous,initial,policy,motion_contact_failure):
    failure=_check_platform(context,data,r,duration,previous,initial,policy,motion_contact_failure)
    if failure:
        return failure
    if r['support_penetration_m']>policy['maximum_support_penetration_m']:
        return 'SETTLING_EXCESS_SUPPORT_PENETRATION'
    if (r['position_displacement_m']>policy['maximum_position_displacement_m']
            or r['orientation_displacement_rad']>policy['maximum_orientation_distance_rad']):
        return 'SETTLING_TARGET_MOVEMENT_OUT_OF_BOUND'
    return None


def prepare(context,data,args,contacts,aperture,motion_contact_failure,check_stop_deadline):
    from . import research_carton_scene,research_fixed_fixture
    m,np,mj=context['model'],context['np'],context['mj']
    output=context['scene'].parent
    path=args.research_carton_settling_policy
    policy=_policy(args,context,path)
    before=read_json(policy['prior_physical_rejection'])
    expected=before
    if 'fresh_reset_geometry' in policy:
        geometry=read_json(policy['fresh_reset_geometry'])
        if (geometry.get('status')!='PRE_REGISTERED_GEOMETRY_PASS'
                or geometry.get('new_mj_step_calls')!=0 or geometry.get('new_yolo_calls')!=0
                or geometry.get('new_formal_attempts')!=0):
            raise ValueError('SETTLING_FRESH_RESET_GEOMETRY_QUALIFICATION_MISSING')
        expected=geometry['selected']
        if (args.run_id!=policy['source_group_id'].rsplit('_physical_source_01',1)[0]+'_independent_settled'
                or float(data.time)!=0. or np.any(data.qvel!=0)
                or expected['in_scope_geometry'] is not True):
            raise ValueError('SETTLING_FRESH_STATE_REQUIRED')
    if (before['reason']!='RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING'
            or not np.array_equal(data.qpos,expected['initial_qpos'])
            or not np.array_equal(data.qvel,expected['initial_qvel'])
            or not np.array_equal(data.ctrl,expected['initial_ctrl'])):
        raise ValueError('SETTLING_ORIGINAL_POSE_OR_SOURCE_REF_MISMATCH')
    try:
        research_carton_scene.check_initial(context,data,contacts(),aperture(),motion_contact_failure,args)
    except ValueError as error:
        if str(error)!=before['reason']:
            raise
    else:
        raise ValueError('SETTLING_NOT_NEEDED_OR_ORIGINAL_PRECONDITION_CHANGED')
    fixture=research_fixed_fixture.validate_static_geometry(context,data)
    roles=_audit_pair(context,data)
    characterization=None
    if args.research_carton_characterization_profile:
        from . import research_carton_characterization
        characterization=research_carton_characterization.Capture(
            context,data,roles,policy,args.research_carton_characterization_profile)
        write_new(output/'characterization_preflight.json',characterization.preflight(fixture,before['reason']))
        if args.research_carton_characterization_check_only:
            return 0
    write_new(output/'support_pair_before_integration.json',dict(model=policy['model'],roles=roles,
        static_fixture=fixture,initial_support_records=0,guard=before['reason'],physics_steps=0))
    initial=dict(pos=data.xpos[context['target_id']].copy(),quat=data.xquat[context['target_id']].copy(),
        ctrl=data.ctrl.copy(), targets=context['targets'].copy(),mocap_pos=data.mocap_pos.copy(),
        mocap_quat=data.mocap_quat.copy())
    up=-m.opt.gravity/np.linalg.norm(m.opt.gravity)
    start=time.monotonic()
    deadline=start+policy['wall_limit_s']
    last_progress=start
    steps=0; streak=0; first=None; active_steps=0; maximum_penetration=0.
    termination='STEP_BUDGET';failure=None
    if characterization:
        policy = dict(policy, force_upward_min_n=characterization.limits['force_up_min_n'])
    rows=output/'trajectory.jsonl'
    with rows.open('x',encoding='utf-8',buffering=1) as trace:
        r=_row(context,data,contacts(),roles,up,aperture,initial,policy,0)
        if characterization:
            characterization.annotate(r,data)
        trace.write(json.dumps(dict(r,stable_sample=False,stable_streak=0,model_sha256=policy['model']['sha256'],
            run_id=args.run_id,source_group_id=policy['source_group_id']),allow_nan=False)+'\n')
        while steps<policy['max_steps']:
            try:
                check_stop_deadline(output,args.run_id,deadline)
                if time.monotonic()-last_progress>policy['inherited_progress_watchdog_s']:
                    raise RuntimeError('PHYSICAL_PROGRESS_WATCHDOG')
                prior_t=float(data.time)
                q=data.qpos.copy();v=data.qvel.copy()
                context['backend']._command_arm_joint_positions(m,data,context['joints'],context['actuators'],context['targets'])
                if not np.array_equal(q,data.qpos) or not np.array_equal(v,data.qvel):
                    raise RuntimeError('CONTROLLER_REWROTE_DYNAMIC_STATE')
                if (not np.array_equal(initial['ctrl'],data.ctrl) or not np.isfinite(data.ctrl).all()
                        or np.any(data.ctrl<m.actuator_ctrlrange[:,0]) or np.any(data.ctrl>m.actuator_ctrlrange[:,1])):
                    raise RuntimeError('CONTROL_LIMIT_OR_REFERENCE_CHANGED')
                began=time.monotonic()
                mj.mj_step(m,data)
                last_progress=time.monotonic()
                elapsed=last_progress-began;steps+=1
                if not _finite(data,np):
                    np.savez(output/'nonfinite_step.npz',qpos=data.qpos,qvel=data.qvel,qacc=data.qacc,ctrl=data.ctrl)
                    raise RuntimeError('NONFINITE_STATE')
                mj.mj_forward(m,data)
                if not _finite(data,np):
                    np.savez(output/'nonfinite_step.npz',qpos=data.qpos,qvel=data.qvel,qacc=data.qacc,ctrl=data.ctrl)
                    raise RuntimeError('NONFINITE_STATE')
                r=_row(context,data,contacts(),roles,up,aperture,initial,policy,steps)
                if characterization:
                    failure=_check_platform(context,data,r,elapsed,prior_t,initial,policy,motion_contact_failure)
                    failure,stable=characterization.observe(r,data,failure)
                else:
                    failure=_check_step(context,data,r,elapsed,prior_t,initial,policy,motion_contact_failure)
                    stable=bool(r['active_support'] and not failure
                        and r['linear_speed_m_s']<=policy['terminal_linear_speed_max_m_s']
                        and r['angular_speed_rad_s']<=policy['terminal_angular_speed_max_rad_s'])
                streak=streak+1 if stable else 0
                if r['active_support']:
                    active_steps+=1
                    if first is None:first=steps
                maximum_penetration=max(maximum_penetration,r['support_penetration_m'])
                trace.write(json.dumps(dict(r,stable_sample=stable,stable_streak=streak,
                    model_sha256=policy['model']['sha256'],run_id=args.run_id,
                    source_group_id=policy['source_group_id'],mj_step_wall_s=elapsed,guard_failure=failure),
                    allow_nan=False)+'\n')
                if failure:
                    raise RuntimeError(failure)
                check_stop_deadline(output,args.run_id,deadline)
                if characterization and streak>=policy['stationary_required_samples']:
                    termination='STATIONARY_WINDOW_COMPLETE'
                    break
            except Exception as exc:
                termination='GUARD_STOP';failure=str(exc)
                break
    passed=(not failure and (steps==policy['max_steps'] or termination=='STATIONARY_WINDOW_COMPLETE')
            and streak>=policy['stationary_required_samples'])
    if characterization:
        status=('CHARACTERIZATION_GUARD_STOP' if failure else 'CHARACTERIZATION_PASS' if passed
                else 'SETTLING_NOT_STATIONARY_WITHIN_BUDGET')
        extra=dict(mode='SETTLING_CHARACTERIZATION',
            characterization_profile=reference(args.research_carton_characterization_profile),
            characterization_completed=not bool(failure), motion_permission=False,
            stationarity_scope='simulation diagnostic for audit-only state restoration',
            window=characterization.window_summary() if passed else None)
    else:
        status='SETTLING_SUPPORT_PASS' if passed else 'SETTLING_BLOCKED'
        extra={}
    t=float(data.time)
    state=np.empty(mj.mj_stateSize(m,context['spec']))
    mj.mj_getState(m,data,state,context['spec'])
    snapshot=None
    if np.isfinite(state).all():
        snapshot=write_new(output/('physically_settled_initial_state.json' if passed else 'unqualified_last_state.json'),
            dict(kind='physically_settled_initial_state' if passed else 'unqualified_last_state',passed=passed,
                 source_group_id=policy['source_group_id'], source_run_id=args.run_id, model_sha256=policy['model']['sha256'],
                 policy=reference(path), fixture=policy['fixture'], scene=policy['scene'], original_initial=policy['initial_scene'],
                 source_step=steps, source_simulated_seconds=t, source_trajectory=reference(rows),
                 state_spec=int(context['spec']), state=state.tolist(), qpos=data.qpos.tolist(), qvel=data.qvel.tolist(),
                 ctrl=data.ctrl.tolist(), stable_window_step_start=steps-streak+1 if passed else None,
                 stable_window_step_end=steps if passed else None,
                 scope='settling evidence for reconstruction only, no completed motion stage or execution permit',**extra))
    receipt=write_new(output/'settling_result.json',dict(schema=1,passed=passed,
        status=status,steps=steps,simulated_seconds=t,
        active_support_steps=active_steps,first_active_step=first,terminal_stable_samples=streak,
        stable_window_step_start=steps-streak+1 if passed else None,stable_window_step_end=steps if passed else None,
        policy=reference(path), model=policy['model'], fixture=policy['fixture'], original_start_guard=before['reason'],
        load_n=float(m.body_mass[context['target_id']]*np.linalg.norm(m.opt.gravity)),
        maximum_penetration_m=maximum_penetration,termination=termination,guard_failure=failure,
        terminal_observation=r, trajectory=reference(rows),snapshot=snapshot,wall_s=time.monotonic()-start,
        original_worker_formal_trial=False, real_motion_authorized=False,support_force_time_scope='mj_forward solve at post-step state',**extra))
    print(json.dumps(dict(status=status,steps=steps,receipt=receipt)))
    return 0 if passed or (characterization and not failure) else 1


def reconstruct(context,args,contacts,aperture,motion_contact_failure,data):
    if args.research_carton_characterization_profile:
        from . import research_carton_post_settle
        from .research_carton_characterization import Capture
        metadata=json.loads(args.research_carton_settled_initial.read_text())
        policy=_policy(args,context,checked_path(metadata['policy']))
        capture=Capture(context,data,_audit_pair(context,data),policy,args.research_carton_characterization_profile)
        def audit_sample(c,d,row,_elapsed,_previous,baseline,p,guard):
            # Audit reload performs no physical step. Source timing is confirmed
            # separately against actual archived physical rows, not resynthesized.
            code=_check_platform(c,d,row,None,None,baseline,p,guard)
            capture.annotate(row,d)
            return code or capture.static_failure(row,d,support_required=True)
        return research_carton_post_settle.reconstruct(
            context,args,contacts,aperture,motion_contact_failure,data,
            load_policy=_policy,recheck_characterization_sample=audit_sample)
    from .motion_stage_component import MotionStage
    from . import research_carton_scene,research_fixed_fixture
    source=args.research_carton_settled_initial
    value=json.loads(source.read_text())
    source_file=checked_path(value['source_trajectory'])
    if (value['kind']!='physically_settled_initial_state' or value.get('passed') is not True
            or value['state_spec']!=int(context['spec']) or value['model_sha256']!=context['manifest']['model_sha256']
            or value['fixture']!=reference(args.research_fixed_fixture_contract)
            or value['original_initial']!=reference(args.initial_scene) or not 0<value['source_step']<=500):
        raise ValueError('SETTLING_RECONSTRUCTION_IDENTITY_MISMATCH')
    policy=_policy(args,context,checked_path(value['policy']))
    result=read_json(reference(source.parent/'settling_result.json'))
    if result.get('passed') is not True or result['snapshot']!=reference(source) or result['trajectory']!=value['source_trajectory']:
        raise ValueError('SETTLING_RECONSTRUCTION_SEAL_MISMATCH')
    last=json.loads(source_file.read_text().splitlines()[-1])
    if last['step']!=value['source_step'] or last['simulated_seconds']!=value['source_simulated_seconds']:
        raise ValueError('SETTLING_RECONSTRUCTION_FINAL_STEP_MISMATCH')
    mj,m,np=context['mj'],context['model'],context['np']
    destination=context['scene'].parent
    old_reference=context['targets'].copy()
    # The audit worker allocated this fresh MjData through the normal original reset.
    # Reuse the original exact all-non-time state import; do not alter q/v or targets.
    MotionStage.restore(SimpleNamespace(c=context,snapshot=value),data)
    stored=np.asarray(value['state'])
    bits=int(context['spec'])
    restored=np.empty_like(stored)
    mj.mj_getState(m,data,restored,bits)
    source_time_rebased_correctly=(stored[0]==value['source_simulated_seconds'] and restored[0]==0.)
    non_time_preserved=np.array_equal(stored[1:],restored[1:])
    if not source_time_rebased_correctly or not non_time_preserved:
        raise ValueError('SETTLING_PHYSICAL_RESTORE_CHANGED_STATE')
    mj.mj_forward(m,data)
    state_preserved=bool(np.array_equal(data.qpos,value['qpos']) and np.array_equal(data.qvel,value['qvel'])
                         and np.array_equal(data.ctrl,value['ctrl']) and np.array_equal(old_reference,context['targets']))
    if not state_preserved:
        raise ValueError('SETTLING_FORWARD_CHANGED_QPOS_QVEL_CTRL_OR_REFERENCE')
    fixed=research_fixed_fixture.validate_static_geometry(context,data)
    roles=_audit_pair(context,data)
    pairs=contacts()
    support=_measure(context,data,pairs,roles,-m.opt.gravity/np.linalg.norm(m.opt.gravity))
    reason=None; explicit=None
    try:
        research_carton_scene.check_initial(context,data,pairs,aperture(),motion_contact_failure,args)
    except ValueError as error:
        reason=str(error)
    try:
        research_carton_scene.require_stationary_contact(pairs,motion_contact_failure)
    except ValueError as error:
        explicit=str(error)
    signs=[p['distance_m'] for p in support]
    q=data.qpos[m.jnt_qposadr[context['joints']]]
    write_new(destination/'reconstruction_result.json',dict(schema=1,source=reference(source),source_step=value['source_step'],
        source_simulated_seconds=value['source_simulated_seconds'],new_clock_s=float(data.time),
        state_preserved=state_preserved,non_time_integration_bits_preserved_at_import=bool(non_time_preserved),
        reconstructed_support_positive_n=sum(s['support_force_up_n'] for s in support),
        reconstructed_support=support,passed=reason is None and explicit is None,original_guard_reason=reason,
        original_contact_subguard_reason=explicit,fixed_geometry=fixed,
        original_joint_to_ctrl_exact=bool(np.array_equal(q,old_reference)), original_qvel_all_zero=bool(np.all(data.qvel==0)),
        max_joint_reference_error_by_native_units=float(np.max(abs(q-old_reference))),
        max_abs_qvel_by_native_units=float(np.max(abs(data.qvel))),
        min_target_support_distance_m=min(signs) if signs else None,
        original_support_penetration_criterion_would_reject=bool(signs and min(signs)<-1e-9),
        qualification_scope='independent reconstruction at step zero; raw original guards run on measured state',
        model_sha256=value['model_sha256'],scene=policy['scene'], steps=0, execution_authority=False))
    return 0 if reason is None and explicit is None else 1
