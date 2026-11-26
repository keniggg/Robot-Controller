"""Execute one reviewed noncontact reference schedule through the original worker."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import sys
import time
import traceback
import xml.etree.ElementTree as ET

from .research_control_handoff import (
    COLLISION_MODEL, GUARD_LIMITS, HISTORICAL_FIXTURE, NAMES, SUPPORT,
    b64_equal, command_legal, crop, feedback_legal, need,
)

HISTORICAL_HANDOFF_SHA = 'ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'
DT = .002
PHASES = ('initial_observe', 'transition', 'motion', 'terminal_hold')
CAMERA = 'unknown_rgbd'
APPEARANCE_REFERENCE = [0, 0, 0, 1]
PREFLIGHT_STATUSES = {'no_detection', 'qualified_anchor', 'accepted_mask_quality_failed'}


def parse_options(argv):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument('--research-contact-coobs', type=Path, required=True)
    p.add_argument('--observation-run-id', required=True)
    p.add_argument('--research-contact-coobs-check-only', action='store_true')
    args = p.parse_args(argv)
    need(re.fullmatch(r'[A-Za-z0-9_.-]{1,160}', args.observation_run_id) is not None,
         'OBS_RUN_ID_INVALID')
    return args


def sampled_schedule(np, trajectory, admission, source, bounds, ref_sha, parent_sha):
    """Check the exact reference bytes bound by the native admission, plus units and timing."""
    need(admission['status'] == 'PASS' and admission['reference_sha256'] == ref_sha and
         admission['source_sha256'] == parent_sha != HISTORICAL_HANDOFF_SHA and
         admission['model_sha256'] == COLLISION_MODEL and
         admission['source_step'] == source['source_step'] and admission['source_time_s'] == source['simulation_time_s'] and
         all(admission[k] is True for k in ('original_native_planned', 'original_native_retimed',
             'post_transition_dense_fcl_pass', 'all_reference_fcl_valid')) and
         admission['native_trajectory_duration_s'] > 0,
         'OBS_NATIVE_ADMISSION_MISMATCH')
    samples = trajectory['samples']
    need(5 <= len(samples) and len(samples) == trajectory['steps']+1 and admission['checked_reference_count'] == len(samples) and
         trajectory['dt_s'] == DT and tuple(trajectory['joint_names']) == NAMES[:6] and
         tuple(trajectory['fixed_finger_ctrl_m']) == (-.025, .025) and
         trajectory['source_group_id'] == source['source_group_id'] and trajectory['continuation_of'] == source['run_id'],
         'OBS_SCHEDULE_SCOPE_MISMATCH')
    pos = np.asarray([r['arm_position_rad'] for r in samples], dtype=np.float64)
    vel = np.asarray([r['arm_velocity_rad_s'] for r in samples], dtype=np.float64)
    acc = np.asarray([r['arm_acceleration_rad_s2'] for r in samples], dtype=np.float64)
    full = np.column_stack((pos, np.tile([-.025, .025], (len(samples), 1))))
    for a in (pos, vel, acc):
        need(a.shape == (len(samples), 6) and np.isfinite(a).all(), 'OBS_SCHEDULE_NONFINITE_OR_SHAPE')
    need(all(command_legal(np, q, bounds) for q in full), 'OBS_SCHEDULE_CMD_LIMIT')
    need(b64_equal(np, full[0], source['ctrl']), 'OBS_FIRST_REFERENCE_DISCONTINUITY')
    vmax = np.asarray(trajectory['limits']['arm_velocity_rad_s'], dtype=np.float64)
    amax = np.asarray(trajectory['limits']['arm_acceleration_rad_s2'], dtype=np.float64)
    need(vmax.shape == amax.shape == (6,) and np.isfinite(vmax).all() and np.isfinite(amax).all()
         and np.all(vmax > 0) and np.all(amax > 0) and np.all(vmax <= GUARD_LIMITS['max_arm_speed_rad_s']),
         'OBS_SCHEDULE_LIMITS_INVALID')
    need(np.all(np.abs(vel) <= vmax + 1e-8) and np.all(np.abs(acc) <= amax + 1e-6),
         'OBS_SCHEDULE_REPORTED_REFERENCE_RATE_LIMIT')
    need(np.all(np.abs(np.diff(pos, axis=0)) <= (vmax + 1e-8)*DT) and
         np.all(np.abs(np.diff(pos, n=2, axis=0)) <= (amax + 1e-6)*DT*DT),
         'OBS_SCHEDULE_APPLIED_REFERENCE_RATE_LIMIT')
    phase_indices = []
    for i, r in enumerate(samples):
        need(r['step'] == i and abs(r['elapsed_simulation_s']-i*DT) < 1e-11,
             'OBS_SCHEDULE_STEP_OR_CLOCK')
        phase_indices.append(PHASES.index(r['phase']))
    need(sorted(set(phase_indices)) == [0, 1, 2, 3] and phase_indices == sorted(phase_indices),
         'OBS_SCHEDULE_PHASE_ORDER')
    for i, phase in enumerate(phase_indices):
        if phase == 0:
            need(b64_equal(np, full[i], source['ctrl']), 'OBS_INITIAL_REFERENCE_CHANGED')
        if phase == 3:
            need(b64_equal(np, full[i], full[-1]), 'OBS_TERMINAL_REFERENCE_CHANGED')
    checkpoints = trajectory['checkpoints']
    end = len(samples)-1
    if not (0 < checkpoints['transition_end'] < checkpoints['motion_mid'] < checkpoints['end'] == end):
        raise ValueError('OBS_CHECKPOINT_ORDER')
    transition = checkpoints['transition_end']
    motion_start = phase_indices.index(2)
    motion_end = phase_indices.index(3)-1
    source_arm = [source['robot_named_qpos'][n] for n in NAMES[:6]]
    need(transition in (motion_start-1, motion_start) and
         b64_equal(np, pos[transition], source_arm) and
         motion_start <= checkpoints['motion_mid'] <= motion_end and
         np.max(np.abs(pos[-1]-pos[transition])) > 1e-6,
         'OBS_NATIVE_ACTUAL_START_OR_NONZERO_MOTION_MISMATCH')
    full.flags.writeable = False
    return samples, full, checkpoints



def validate_preflight_frame(row, run_id, camera_id, source_step, initial_time_s):
    """Only an actual fully delivered frozen observation can authorize RUN."""
    need(row['detection_status']=='qualified_anchor' and row['accepted_detector_anchor'] is True,
         'OBS_PREFLIGHT_NO_QUALIFIED_NEW_CAMERA_ANCHOR')
    need(row['sequence_phase']=='PREFLIGHT' and row['frame_id']==-1 and row['frame_uid'] and
         row['run_id']==run_id and row['source_step']==row['delivery_step']==source_step and
         row['source_time_s']==row['delivery_time_s']==initial_time_s and row['camera_id']==CAMERA and
         row['camera_numeric_id']==camera_id and row['detection_scheduled'] is True and
         row['consumer_completed'] is True, 'OBS_PREFLIGHT_FRAME_IDENTITY_OR_CONSUMPTION')
    stamps=[row[k] for k in ('capture_started_ns','capture_complete_ns','rgbd_persisted_ns','enqueue_ns',
                             'inference_started_ns','inference_complete_ns','published_ns','received_ns',
                             'used_ns','processing_completed_ns')]
    need(all(type(n) is int and n>0 for n in stamps) and stamps==sorted(stamps) and
         stamps[-1]>stamps[0], 'OBS_PREFLIGHT_TIME_ORDER')
    return True


def validate_sequence_reset(reset, first_delivery):
    """A warmup/preflight packet cannot seed the formal observation history."""
    need(reset['status']=='RUN_SEQUENCE_READY' and reset['first_run_frame_id']==0 and
         reset['preflight_frame_uid']==first_delivery['frame_uid'] and
         reset['prior_data_reused_as_formal_exposure'] is False and
         all(reset[k] is True for k in ('scheduler_reset','consumer_history_reset',
             'tracker_and_q1_histories_reset','resources_reused')) and
         reset['reset_monotonic_ns']>=first_delivery['processing_completed_ns'],
         'OBS_SEQUENCE_RESET_NOT_EVIDENCED')
    return True


def validate_appearance(row, config_sha, model_sha, renderer_sha, condition_id):
    actual = row['appearance']
    need(actual['config_sha256'] == config_sha and actual['condition_id'] == condition_id and
         actual['physical_model_sha256'] == actual['visual_model_source_sha256'] == model_sha and
         actual['renderer_sha256'] == renderer_sha and actual['scene_worktop_rgba'] == APPEARANCE_REFERENCE,
         'APPEARANCE_FRAME_NOT_BOUND_TO_REFERENCE')


def fresh_first_anchor(row, reset, run_id, camera_id, source_step, initial_time_s):
    need(row['run_id'] == run_id and row['sequence_phase'] == 'RUN' and
         row['formal_run_exposure'] is True and row['frame_id'] == 0 and
         row['frame_uid'] == f'{run_id}:RUN:0' and row['frame_uid'] != reset['preflight_frame_uid'] and
         row['phase'] == 'initial_observe' and row['camera_id'] == CAMERA and
         row['camera_numeric_id'] == camera_id and row['source_step'] == row['delivery_step'] == source_step and
         row['source_time_s'] == row['delivery_time_s'] == initial_time_s and row['consumer_completed'] is True and
         row['detection_scheduled'] is True and row['frame_dropped'] is False,
         'APPEARANCE_FORMAL_FIRST_FRAME_IDENTITY')
    stamps = [reset['reset_monotonic_ns'], *(row[k] for k in (
        'capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns','inference_complete_ns',
        'published_ns','received_ns','used_ns','processing_completed_ns'))]
    need(all(type(n) is int and n > 0 for n in stamps) and stamps == sorted(stamps) and
         stamps[0] < stamps[-1], 'APPEARANCE_FORMAL_FIRST_FRAME_CLOCK')
    return (row['detection_status'] == 'qualified_anchor' and row['accepted_detector_anchor'] is True and
            row['prediction_valid'] is True)


def run(argv, *, step_engine, write_reference, check_stop_deadline):
    # Only owner invocation wrappers maintain these counters. Exceptions before
    # opening the physical trace still receive a non-ambiguous execution receipt.
    counters={'real_mj_step_calls':0,'ctrl_write_calls':0}

    def count_step(*args):
        counters['real_mj_step_calls'] += 1
        return step_engine(*args)

    def count_write(*args):
        counters['ctrl_write_calls'] += 1
        return write_reference(*args)

    try:
        return _run(argv, step_engine=count_step, write_reference=count_write,
                    check_stop_deadline=check_stop_deadline, counters=counters)
    except Exception as exc:
        location=os.environ.get('SIMULATION_VALIDATION_OUTPUT')
        if location and os.environ.get('INTEGRATED_SANDBOX')=='1':
            from .evidence import write_new
            write_new(Path(location)/'worker_exception.json', dict(
                status='WORKER_EXCEPTION',error_type=type(exc).__name__,message=str(exc),
                traceback=traceback.format_exc(),pid=os.getpid(),**counters))
        raise


def _run(argv, *, step_engine, write_reference, check_stop_deadline, counters):
    from .a_dynamic_model import load_engine
    from .cad_aperture import CadAperture
    from .evidence import reference, sha256_file, write_new
    from .research_carton_characterization import Capture, angle
    from .research_carton_settling import _audit_pair, _check_platform, _finite, _row
    from .research_fixed_fixture import validate_static_geometry
    from .trajectory_component import motion_contact_failure
    from .research_contact_runtime import ContactRuntime, evaluate_arrival

    opts = parse_options(argv)
    cfg = opts.research_contact_coobs.resolve(strict=True)
    root = cfg.parent.parent
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True)
    phase_name = 'physical'
    need(not opts.research_contact_coobs_check_only and os.environ.get('INTEGRATED_SANDBOX')=='1'
         and cfg==root/'configs/contact_policy.json' and out.parent==root/'raw'
         and re.fullmatch(r'contact_attempt_[0-9]{3}',out.name) is not None,
         'CONTACT_REQUIRES_ORIGINAL_ISOLATION_IN_NEW_VERSION')
    run_id = opts.observation_run_id
    p = json.loads(cfg.read_bytes())
    receipt = json.loads((root/'configs/protocol.json').read_bytes())
    need(receipt['status']=='CONTACT_PROTOCOL_FROZEN' and
         receipt['policy_sha256']==sha256_file(cfg) and p['run_id']==run_id,
         'CONTACT_PROTOCOL_IDENTITY')
    source_step = p['source_step']
    initial_time_s = p['initial_simulation_time_s']
    source_group = p['source_group_id']
    parent_run = p['continuation_of']
    parent_snapshot_sha = p['source_snapshot']['sha256']
    need(p['kind'] == 'source1562_carton_contact_coobservation_independent_initialization' and
         receipt['task']=='SIM-VT-M3-REAPPEAR-01' and receipt['source_snapshot_id']==parent_snapshot_sha and
         receipt['independent_initializations_new']==1 and type(source_step) is int and source_step>0 and
         math.isfinite(initial_time_s) and abs(source_step*DT-initial_time_s)<1e-10 and
         parent_snapshot_sha != HISTORICAL_HANDOFF_SHA and
         p['hardware_connected'] is False and p['trial_count_max']==1 and p['target_continuation']==SUPPORT and
         p['camera_name']==CAMERA and not p['production_motion_authority'] and
         p['protocol']=='CONTACT_COOBS_01_SAME_PROCESS', 'OBS_INDEPENDENT_POLICY_SCOPE')
    budget = p['budget']
    need(budget['dt_s']==DT and
         0<budget['approach_steps']<budget['max_steps'] and
         budget['max_steps']==budget['approach_steps']+budget['closing_steps']+budget['post_stop_steps'] and
         math.isfinite(budget['wall_limit_s']) and budget['wall_limit_s'] > 0,
         'OBS_BUDGET_INVALID')
    bootstrap_receipt=None
    entered_ns=time.monotonic_ns()
    started=entered_ns/1e9
    if phase_name=='physical':
        bootstrap_receipt=out/'combined_bootstrap.json'
        bootstrap=json.loads(bootstrap_receipt.read_bytes())
        need(bootstrap['status']=='COMBINED_PROCESS_BOOTSTRAP_PASS' and
             bootstrap['pid']==os.getpid() and os.environ.get('OBS_PILOT02_BOOTSTRAP_PID')==str(os.getpid()) and
             0<bootstrap['started_monotonic_ns']<=bootstrap['ready_monotonic_ns']<=entered_ns and
             bootstrap['vision_config_sha256']==p['vision_config']['sha256'], 'OBS_COMBINED_BOOTSTRAP_REQUIRED')
        started=bootstrap['started_monotonic_ns']/1e9
    deadline=started+budget['wall_limit_s']
    def stop_check():
        check_stop_deadline(out, run_id, deadline)

    def locked(ref):
        name = Path(ref['path'])
        need(not name.is_absolute() and '..' not in name.parts, 'OBS_NONLOCAL_INPUT')
        path = (root/name).resolve(strict=True)
        need(root in path.parents and sha256_file(path) == ref['sha256'], 'OBS_LOCK_MISMATCH:'+str(name))
        return path

    def read(ref):
        return json.loads(locked(ref).read_bytes())

    model_path = locked(p['model'])
    source = read(p['source_snapshot'])
    initialization = read(p['independent_source_contract'])
    settling = read(initialization['settling_receipt'])
    locked(initialization['camera_selection_receipt'])
    reference_list = read(p['last_applied_reference'])
    fixture_path = locked(p['historical_fixture'])
    historical_fixture = json.loads(fixture_path.read_bytes())
    settling_fixture_path = locked(p['settling_fixed_fixture'])
    # The original initializer validated the fixture at installation. Its
    # authorization was scoped to settling; fresh P4 receipts authorize motion.
    fixture = json.loads(settling_fixture_path.read_bytes())
    need(all(fixture[key]==historical_fixture[key] for key in ('base_link','observed_support',
         'carton_work_support','allowed_pair','kind','scope')) and
         fixture['model']['sha256']==historical_fixture['model']['sha256']==COLLISION_MODEL and
         fixture['parent_model']['sha256']==historical_fixture['parent_model']['sha256'] and
         fixture['source_group_id']==source_group and
         fixture['authorization_scope']=='single current guarded fixed-reference settling only; no formal trial or hardware authority' and
         settling['fixture']['sha256']==p['settling_fixed_fixture']['sha256'], 'OBS_FRESH_FIXTURE_CHANGED_GEOMETRY')
    settle_receipt = read(p['settle_geometry_receipt'])
    original = read(p['settling_policy'])
    geometry = locked(p['carton_geometry_profile'])
    nominal = read(p['source_initial_configuration'])
    trajectory = read(p['reference_trajectory'])
    admission = read(p['native_admission'])
    closure = read(p['closure_admission'])
    need(closure['status']=='PASS' and closure['model_sha256']==p['model']['sha256'] and
         closure['reference_sha256']==p['reference_trajectory']['sha256'] and
         closure['source_sha256']==p['source_snapshot']['sha256'],
         'CONTACT_CLOSURE_RECEIPT_IDENTITY')
    for proof in p['plan_artifacts']:
        locked(proof)
    vcfg = locked(p['vision_config'])
    appearance_path = locked(p['appearance_config'])
    appearance = json.loads(appearance_path.read_bytes())
    appearance_sha = p['appearance_config']['sha256']
    renderer_sha = json.loads(vcfg.read_bytes())['dependencies']['renderer']['sha256']
    need(appearance['condition_id'] == 'D' and appearance['scope'] == 'renderer_only' and appearance['geom_name'] == 'carton_work_support_geom' and
         appearance['model_sha256'] == COLLISION_MODEL and appearance['renderer_sha256'] == renderer_sha and
         appearance['rgba'] == APPEARANCE_REFERENCE,
         'APPEARANCE_REFERENCE_CONTRACT')
    need(p['model']['sha256'] == COLLISION_MODEL and
         p['historical_fixture']['sha256'] == HISTORICAL_FIXTURE and
         fixture['scope'] == 'synthetic_simulation_only' and fixture['allowed_pair'] == ['base_link','observed_support'] and
         fixture['model']['sha256'] == COLLISION_MODEL,
         'OBS_FROZEN_MODEL_OR_MOUNT_IDENTITY')
    need({Path(v.attrib['file']).name for v in ET.parse(model_path).findall('.//*[@file]')} ==
         {locked(a).name for a in p['model_assets']}, 'OBS_MODEL_ASSET_MISMATCH')
    source_ids = {key: initialization[key] for key in (
        'parent_snapshot_id','initialization_group_id','physical_source_group_id','object_instance_id',
        'rollout_id','camera_condition_id')}
    need(initialization['status']=='PASS_FRESH_SETTLED_SOURCE_AND_FROZEN_CAMERA' and
         initialization['source_snapshot']==p['source_snapshot'] and
         source_ids['parent_snapshot_id']==parent_snapshot_sha and source_ids['physical_source_group_id']==source_group and
         source_ids['rollout_id']==run_id and source['run_id']==parent_run and source['source_step']==source_step and
         source['simulation_time_s']==initial_time_s and source['source_group_id']==source_group and
         source['model_sha256']==COLLISION_MODEL and source['is_independent_source_group'] is True and
         initialization['fresh_independent_initialization'] is True and
         initialization['camera_frozen_before_inference'] is True and
         settling['status']==initialization['settling_pass_status'] and
         settling['terminal_observation']==initialization['terminal_feedback'], 'OBS_FRESH_SETTLED_SOURCE_MISMATCH')
    source_terminal = initialization['terminal_feedback']
    need(original['model']['sha256'] == COLLISION_MODEL and original['robot_limits'] == GUARD_LIMITS and
         original['dt_s'] == DT and original['individual_step_wall_limit_s'] == budget['step_wall_limit_s'] and
         original['inherited_progress_watchdog_s'] == budget['progress_watchdog_s'],
         'OBS_ARCHIVED_RUNTIME_GUARD_CHANGED')
    engine_started_ns=time.monotonic_ns()
    mj,np,engine=load_engine()
    if phase_name=='physical':
        vision_lock=json.loads(vcfg.read_bytes())
        canonical_np=sys.modules['numpy']
        canonical_mj=sys.modules['mujoco']
        np_source=vision_lock['dependencies']['numpy_init']
        np_path=Path(np.__file__).resolve(strict=True)
        mj_path=Path(mj.__file__).resolve(strict=True)
        origin=bootstrap['module_origins']
        np_sha,mj_sha=sha256_file(np_path),sha256_file(mj_path)
        need(np is canonical_np and np.__version__=='1.24.4'==origin['numpy']['version'] and
             str(np_path)==np_source['path']==origin['numpy']['file'] and np_sha==np_source['sha256']==origin['numpy']['sha256'] and
             mj is canonical_mj and mj.__version__==vision_lock['mujoco_version']==origin['mujoco']['version'] and
             mj_path.parent.parent==Path(vision_lock['mujoco_path']).resolve() and str(mj_path)==origin['mujoco']['file'] and
             mj_sha==origin['mujoco']['sha256'], 'OBS_COMBINED_ENGINE_INSTANCE_MISMATCH')
        write_new(out/'engine_numeric_binding.json',dict(status='ENGINE_CANONICAL_NUMERIC_PASS',pid=os.getpid(),
            numpy_is_canonical=True,mujoco_is_canonical=True,numpy_version=np.__version__,
            numpy_module_path=str(np_path),numpy_module_sha256=np_sha,
            mujoco_version=mj.__version__,mujoco_module_path=str(mj_path),mujoco_module_sha256=mj_sha,
            bootstrap=reference(bootstrap_receipt),engine_load_wall_ns=time.monotonic_ns()-engine_started_ns))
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
    need(b64_equal(np, source_vector, integration_state()) and data.time == initial_time_s and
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
         data.time == initial_time_s and _finite(data,np) and np.isfinite(warm_after).all() and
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
         all(b64_equal(np,data.qpos[qa],source_terminal[k]) for k in ('robot_qpos',)) and
         b64_equal(np,data.qvel[va],source_terminal['robot_qvel']), 'OBS_REAL_STATE_OR_CTRL_RANGE')
    frozen_refs = reference_list['control_reference']
    need(b64_equal(np, source_ctrl, frozen_refs), 'OBS_OLD_APPLIED_REFERENCE_MISMATCH')
    samples, packet, checkpoints = sampled_schedule(np, trajectory, admission, source, bounds,
        p['reference_trajectory']['sha256'], p['source_snapshot']['sha256'])
    need(len(samples)-1 == budget['approach_steps'], 'CONTACT_FROZEN_APPROACH_BUDGET_MISMATCH')
    gate=read(p['reappearance_gate'])
    need(p['reappearance_gate']==admission['reappearance_gate'] and
         gate['status']=='REFERENCE_GEOMETRY_SEQUENCE_PASS' and gate['source_sha256']==parent_snapshot_sha and
         gate['reference_sha256']==p['reference_trajectory']['sha256'] and
         0<gate['outside_evidence_first']<gate['outside_evidence_end_exclusive']<gate['reentry_anchor_first']<
         gate['continue_approach_step']<budget['approach_steps'] and
         gate['use_ground_truth_in_runtime'] is False and gate['force_quality_state'] is False,
         'CONTACT_FROZEN_REAPPEARANCE_GATE_BINDING')
    outside_evidence = []
    post_anchor_updates = []
    recovered_anchor = None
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
    any_finger_reference_change = False
    live_phase = 'initial_observe'
    runtime = ContactRuntime(out, root, run_id, mj, np, model, data, p,
        closure, source, cap, qa, va, qbounds, bounds, source_ctrl)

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
        return dict(run_id=run_id,source_run_id=parent_run,continuation_of=parent_run,source_group_id=source_group,
            is_independent_source_group=True,**source_ids,model_sha256=COLLISION_MODEL,state_spec=int(spec),step=cur_step,
            source_step=source_step+cur_step,simulated_seconds=float(data.time),simulation_time_s=float(data.time),
            source_time_s=initial_time_s,elapsed_simulation_s=float(data.time)-initial_time_s,monotonic_ns=time.monotonic_ns(),
            camera_name=CAMERA,camera_id=int(camera),camera_world_pos_m=crop(data.cam_xpos[camera]),
            camera_world_rotation_3x3=data.cam_xmat[camera].reshape(3,3).tolist(),
            phase=samples[cur_step]['phase'] if cur_step<=budget['approach_steps'] and live_phase!='finite_closure' else live_phase)

    def named(a):
        return dict(zip(NAMES,crop(a)))

    def snapshot():
        return dict(state=crop(integration_state()),qpos=crop(data.qpos),qvel=crop(data.qvel),ctrl=crop(data.ctrl),
            robot_named_qpos=named(data.qpos[qa]),robot_named_qvel=named(data.qvel[va]),world_objects=world_objects(),
            carton_free_qpos=crop(data.qpos[tq:tq+7]),carton_free_qvel=crop(data.qvel[tv:tv+6]),**identity())

    def row(reference_index, previous=None, duration=None, command=None):
        expected = packet[reference_index] if command is None else command
        c['targets'] = expected
        x = _row(c,data,contacts(),roles,up,lambda: aperture.measure(data),baseline,original,cur_step)
        cap.annotate(x,data)
        # The inherited guard compares actual control to the current *admitted* packet.
        # Mocap, force and drift baselines remain the original restored data.
        current = dict(baseline, ctrl=expected, targets=expected)
        contact_phase = live_phase in ('finite_closure','post_stop_observe')
        measured, precise_failure = runtime.classify(data,live_phase) if contact_phase else ([],None)
        exemptions = {int(item['contact_index']) for item in measured if item['pad_region_qualified']} if not precise_failure else set()
        # Apply the inherited collision evaluator to every pair except an exact
        # phase-verified target/pad contact. The unfiltered solver data are saved.
        def phase_contact_check(pairs):
            if precise_failure:
                return precise_failure
            return motion_contact_failure([pair for i,pair in enumerate(pairs) if i not in exemptions])
        error = _check_platform(c,data,x,duration,previous,current,original,phase_contact_check)
        error = error or runtime.support_failure(x,data,nom,nomq,angle,contact_phase)
        if not error and (not b64_equal(np,data.ctrl,expected) or
                          (not contact_phase and not b64_equal(np,data.ctrl[-2:],source_ctrl[-2:]))):
            error = 'OBS_SCHEDULE_OR_FINGER_REFERENCE_MISMATCH'
        if not error and not feedback_legal(np,data.qpos[qa],qbounds):
            error = 'OBS_OBSERVED_MECHANICAL_RANGE'
        target_touch = any('diagnostic_target' in (k['body1'],k['body2']) and
                           k['body1']!=k['body2'] and not k['target_support'] for k in x['all_pairs'])
        if not error and target_touch and not contact_phase:
            error = 'OBS_NONCONTACT_TARGET_TOUCHED'
        x['strict_pad_contacts'] = measured
        x['forbidden_non_support_pairs'] = [pair for i,pair in enumerate(x['all_pairs'])
            if i not in exemptions and not pair['target_support'] and pair['body1']!=pair['body2']]
        delta = data.qpos[qa]-expected
        names = identity()
        x['support_guard_stage'] = x.pop('stage')
        x.update(names,stage=names['phase'],qpos=crop(data.qpos),qvel=crop(data.qvel),ctrl=crop(data.ctrl),
            robot_named_qpos=named(data.qpos[qa]),robot_named_qvel=named(data.qvel[va]),
            applied_reference_index=reference_index if not contact_phase else None,
            applied_reference=samples[reference_index] if not contact_phase else None,
            actual_phase_reference=named(expected),
            reference_scope='frozen_native_approach' if not contact_phase else 'bounded_closure_or_held_reference',
            current_control_reference=named(expected),tracking_error=named(delta),
            arm_tracking_error_rad=float(np.max(np.abs(delta[:6]))),
            finger_tracking_error_m=float(np.max(np.abs(delta[6:]))),
            mimic_residual_m=float(data.qpos[qa[-2]]+data.qpos[qa[-1]]),
            actual_robot_target_contact=target_touch,guard_failure=error,runtime_guard_status='STOP' if error else 'PASS',
            ctrl_writer_calls=writes,ctrl_value_change_calls=changes)
        return x

    stop_check()
    first = row(0)
    need(b64_equal(np,first['camera_world_pos_m'],initialization['camera_world_pos_m']) and
         b64_equal(np,first['camera_world_rotation_3x3'],initialization['camera_world_rotation_3x3']),
         'OBS_INITIAL_CAMERA_CONDITION_CHANGED')
    need(first['active_support'] and not first['guard_failure'], 'OBS_ACTUAL_START_GUARD_REJECTED')
    for field in ('target_pos_m','target_quaternion_wxyz','support_penetration_m'):
        need(first[field] == source_terminal[field], 'OBS_PARENT_FEEDBACK_MISMATCH:'+field)
    need(abs(first['opening_m']-source_terminal['opening_m']) < 1e-14, 'OBS_PARENT_APERTURE_MISMATCH')
    # Solved force is a derived measurement recomputed by mj_forward on the
    # restored state. Qualification uses the actual original support guard above.
    source_force=float(source_terminal['support_force_up_n'])
    restored_force=float(first['support_force_up_n'])
    write_new(out/'restored_support_comparison.json',dict(
        source_solved_force_up_n=source_force,restored_solved_force_up_n=restored_force,
        difference_n=restored_force-source_force,source_time_s=initial_time_s,
        identity_fields=('target_pos_m','target_quaternion_wxyz','support_penetration_m'),
        current_support_guard='PASS',current_active_support=True,
        scope='recomputed force under inherited support guard; previous force retained for comparison'))
    start_snapshot = out/'start_snapshot.json'
    write_new(start_snapshot,snapshot())
    scope = dict(run_id=run_id,continuation_of=parent_run,source_group_id=source_group,
        source_step=source_step,source_time_s=initial_time_s,model_sha256=COLLISION_MODEL,policy=reference(cfg),
        source_snapshot=p['source_snapshot'],native_admission=p['native_admission'],reference_trajectory=p['reference_trajectory'],
        initial_actual_snapshot=reference(start_snapshot),recovered_full_state_bit_exact=True,
        appearance_config=p['appearance_config'],independent_source_contract=p['independent_source_contract'],
        settling_fixed_fixture=p['settling_fixed_fixture'],
        first_formal_anchor_gates_execution_only=True,closure_admission=p['closure_admission'],
        trajectory_family_id='KNOWN_CARTON_CONTACT_COOBS_01',observation_branch_id='nominal_online',
        restore_verification=reference(out/'restore_verification.json'),actuator_command_owner='original a_physics_worker backend',
        ref0_bit_exact=True,fixed_finger_ctrl_m=crop(source_ctrl[-2:]),**source_ids,
        normal_trajectory_planner_invocations_inside_worker=0,hardware_connected=False,production_motion_authority=False)
    if phase_name == 'preflight':
        write_new(out/'observation_preflight.json',dict(status='OBSERVATION_PREFLIGHT_PASS',new_mj_steps=0,
            ctrl_write_calls=0,last_applied_reference=crop(source_ctrl),budget=budget,checkpoints=checkpoints,**scope))
        return 0


    from .observation_pilot_vision import ObservationVision

    def elapsed():
        return float(data.time)-initial_time_s

    trace_path = out/'trajectory.jsonl'
    nonfinite_path = out/'nonfinite_trigger.npz'
    refs = {0: 'start', **{step: key for key, step in checkpoints.items()}}
    saved = {'start': reference(start_snapshot)}
    last_checked = snapshot()
    last_row = first
    result = 'OBSERVATION_PLANNED_SCHEDULE_COMPLETED'
    failure = None
    vision = None
    visual_count = 0
    waiting_s = physics_s = controller_s = serialization_s = forward_and_guard_s = 0.
    first_matches = None
    acquisition_stage='INITIALIZE'
    ready_receipt=None
    running_started=None
    running_completed=None
    final_archive_started=None
    vision_init_s=warmup_s=preflight_s=reset_s=close_s=0.
    reset_receipt=None
    runtime_anchor = None
    next_integration_log = None
    pending_exposure = None

    def emit(log, payload):
        nonlocal serialization_s
        began = time.monotonic()
        log.write(json.dumps(payload, separators=(',',':'), allow_nan=False)+'\n')
        log.flush()
        serialization_s += time.monotonic()-began

    def acquire():
        nonlocal waiting_s, visual_count, pending_exposure, recovered_anchor
        if not vision.due(cur_step):
            return
        stop_check()
        copy = snapshot()
        state_before = integration_state()
        began = time.monotonic()
        try:
            observed=vision.capture(copy['state'],copy['source_step'],copy['simulation_time_s'],copy['phase'])
            need(observed['sequence_phase']=='RUN' and observed['frame_id']==visual_count and
                 observed['consumer_completed'] is True, 'OBS_RUN_FRAME_ID_OR_CONSUMPTION')
            visual_count += 1
            if observed.get('m3_result_consumer_completed'):
                need(pending_exposure is None,'OBS_VISUAL_NEXT_INTEGRATION_NOT_ACCOUNTED')
                pending_exposure = observed
            need(observed['detection_status']!='inference_error','OBS_RUN_FROZEN_INFERENCE_ERROR')
            validate_appearance(observed, appearance_sha, COLLISION_MODEL, renderer_sha, appearance['condition_id'])
            # Only the already-published vision receipts are used to authorize the next experiment stage.
            if gate['outside_evidence_first']<=cur_step<gate['outside_evidence_end_exclusive']:
                outside_evidence.append(dict(frame_uid=observed['frame_uid'],frame_id=observed['frame_id'],
                    source_step=observed['source_step'],available=observed['m3_result_available'],
                    detection_status=observed['detection_status'],consume_end_ns=observed['consume_end_ns']))
            if gate['reentry_anchor_first']<=cur_step<=gate['continue_approach_step']:
                accepted=all(observed['m3_result_available'].values())
                if recovered_anchor is None and accepted and observed['accepted_detector_anchor']:
                    recovered_anchor=observed
                elif recovered_anchor is not None and accepted and not observed['accepted_detector_anchor']:
                    tracks=vision.rows_track[-2:]
                    if len(tracks)==2 and all(t['frame_uid']==observed['frame_uid'] and t['m3_update']
                         and t['is_new_observation'] and t['evidence_kind']=='tracker'
                         and t['evidence_frame_id']==observed['frame_id']
                         and t['evidence_source_step']==observed['source_step']
                         and t['last_detector_frame_id']>=recovered_anchor['frame_id'] for t in tracks):
                        post_anchor_updates.append(dict(frame_uid=observed['frame_uid'],frame_id=observed['frame_id'],
                            source_step=observed['source_step'],consume_end_ns=observed['consume_end_ns'],
                            additions={t['method']:t['m3_added_pixels'] for t in tracks}))
        finally:
            waiting_s += time.monotonic()-began
        need(b64_equal(np,state_before,integration_state()), 'OBS_ACQUISITION_ALTERED_WORKER_STATE')
        stop_check()
        return observed

    def record_next_integration(start_ns=None, destination_step=None, status='NOT_REACHED'):
        nonlocal pending_exposure
        if pending_exposure is None:
            return
        frame=pending_exposure
        if start_ns is not None:
            need(frame['consume_end_ns']<=start_ns and destination_step==frame['source_step']+1,
                 'OBS_MJ_STEP_BEFORE_CONSUMPTION_OR_WRONG_SOURCE')
        emit(next_integration_log, dict(frame_uid=frame['frame_uid'],frame_id=frame['frame_id'],run_id=run_id,
            source_step=frame['source_step'],delivery_step=frame['delivery_step'],consume_end_ns=frame['consume_end_ns'],
            next_integration_start_ns=start_ns,next_integration_step=destination_step,
            clock_domain=frame['clock_domain'],pid=os.getpid(),status=status))
        pending_exposure=None

    def check_finite():
        if _finite(data,np):
            return
        if not nonfinite_path.exists():
            np.savez(nonfinite_path,qpos=data.qpos,qvel=data.qvel,ctrl=data.ctrl,qacc=data.qacc,
                     completed_mj_steps=cur_step)
        raise RuntimeError('MUJOCO_NONFINITE_OBSERVATION')

    with trace_path.open('x',encoding='utf-8',buffering=1) as stream:
        emit(stream,first)
        try:
            stop_check()
            initial_live=integration_state()
            need(b64_equal(np,initial_live,source_vector) and data.time==initial_time_s and
                 not any(counters.values()), 'OBS_PRECHECK_START_ALREADY_CHANGED')
            began=time.monotonic()
            try:
                # One resource instance. Cameras render private copied MjData only.
                vision=ObservationVision(out,run_id,model_path,vcfg,mj,preflight_dir=out/'vision_preflight',
                                         appearance_config=appearance_path,m3_required=True)
                vision.bind_result_consumer(runtime.accept_m3_result)
            finally:
                vision_init_s=time.monotonic()-began
            stop_check()
            acquisition_stage='WARMUP'
            preflight_source=snapshot()
            began=time.monotonic()
            try:
                warm=vision.warmup(preflight_source['state'],source_step,initial_time_s)
            finally:
                warmup_s=time.monotonic()-began
            need(warm['status']=='WARMUP_COMPLETE' and warm['sequence_phase']=='WARMUP' and
                 warm['source_step']==source_step and warm['source_time_s']==initial_time_s and warm['frame_id']==-2 and
                 warm['detection_status'] in PREFLIGHT_STATUSES and
                 0<warm['warmup_started_ns']<=warm['inference_started_ns']<warm['inference_complete_ns']
                 <=warm['warmup_completed_ns'], 'OBS_WARMUP_NOT_REAL_FROZEN_INFERENCE')
            stop_check()
            acquisition_stage='PREFLIGHT'
            began=time.monotonic()
            try:
                first_delivery=vision.preflight_capture(preflight_source['state'],source_step,initial_time_s)
                validate_preflight_frame(first_delivery,run_id,camera,source_step,initial_time_s)
                validate_appearance(first_delivery, appearance_sha, COLLISION_MODEL, renderer_sha, appearance['condition_id'])
            finally:
                preflight_s=time.monotonic()-began
            precheck_end=time.monotonic_ns()
            need(b64_equal(np,initial_live,integration_state()) and b64_equal(np,data.ctrl,source_ctrl) and
                 data.time==initial_time_s and cur_step==writes==changes==0 and not any(counters.values()),
                'OBS_PRECHECK_ALTERED_LIVE_PHYSICS')
            acquisition_stage='SEQUENCE_RESET'
            stop_check()
            began=time.monotonic()
            try:
                reset_receipt=vision.begin_run()
                validate_sequence_reset(reset_receipt,first_delivery)
                next_integration_log=(out/'vision/next_integration.jsonl').open('x',encoding='utf-8',buffering=1)
            finally:
                reset_s=time.monotonic()-began
            need(isinstance(reset_receipt,dict) and b64_equal(np,initial_live,integration_state()) and
                 not any(counters.values()),'OBS_SEQUENCE_RESET_ALTERED_LIVE_PHYSICS')
            stop_check()
            tactile_preflight = runtime.preflight()
            need(b64_equal(np,initial_live,integration_state()) and
                 not any(counters.values()), 'CONTACT_TACTILE_PREFLIGHT_CHANGED_STATE')
            acquisition_stage='RUN'
            ready_receipt=out/'same_process_preflight.json'
            write_new(ready_receipt,dict(
                status='SAME_PROCESS_ZERO_STEP_PREFLIGHT_PASS',pid=os.getpid(),run_id=run_id,source_step=source_step,
                source_snapshot=p['source_snapshot'],source_group_id=source_group,clock_s=float(data.time),
                complete_source_integration_vector_unchanged=True,source_ctrl_unchanged=True,
                actual_mj_step_calls=0,actual_ctrl_write_calls=0,setup_budget_s=budget['wall_limit_s'],
                seconds_remaining_before_run=deadline-time.monotonic(),monotonic_ns=precheck_end,
                bootstrap=reference(bootstrap_receipt),engine_binding=reference(out/'engine_numeric_binding.json'),
                warmup=warm,first_delivered_frame=first_delivery,sequence_reset=reset_receipt,
                tactile_preflight=tactile_preflight,**source_ids))
            running_started=time.monotonic()
            progress=running_started
            formal_before_motion = acquire()
            accepted = fresh_first_anchor(formal_before_motion, reset_receipt, run_id, camera,source_step,initial_time_s)
            need(cur_step == writes == 0 and not any(counters.values()) and
                 b64_equal(np,initial_live,integration_state()), 'APPEARANCE_FIRST_FRAME_ALTERED_PHYSICS')
            gate_path = out/'formal_first_anchor_gate.json'
            write_new(gate_path, dict(
                status='PASS' if accepted else 'BLOCKED_NO_QUALIFIED_FORMAL_FIRST_ANCHOR',
                run_id=run_id, frame_id=formal_before_motion['frame_id'], frame_uid=formal_before_motion['frame_uid'],
                detection_status=formal_before_motion['detection_status'],
                source_step=source_step, source_time_s=initial_time_s, source_snapshot_sha256=parent_snapshot_sha,
                model_sha256=COLLISION_MODEL, appearance=formal_before_motion['appearance'], pid=os.getpid(),
                before_any_reference_or_step=True, launch_conditioned_on_fresh_seed=True,
                reference_values_conditioned_on_detector=False, camera_condition_id=source_ids['camera_condition_id'],
                rollout_id=source_ids['rollout_id'],**counters))
            need(accepted,'APPEARANCE_FORMAL_FIRST_FRAME_NO_QUALIFIED_ANCHOR')
            need(formal_before_motion['m3_calibration_passed'] and
                 formal_before_motion['m3_result_consumer_completed'] and
                 all(formal_before_motion['m3_result_available'].values()),'CONTACT_FORMAL_M3_FIRST_RESULT_REJECTED')
            runtime_anchor = formal_before_motion
            runtime.feedback_and_tactile(first)
            runtime.after_step(first, formal_before_motion)
            held_arm = packet[-1][:6]
            while cur_step < budget['max_steps']:
                stop_check()
                need(time.monotonic()-progress <= budget['progress_watchdog_s'],'OBS_PHYSICAL_PROGRESS_WATCHDOG')
                expected_time = cur_step * DT
                need(abs(elapsed()-expected_time) < 1e-9,'OBS_EXECUTION_LOCAL_CLOCK_MISMATCH')
                if cur_step==gate['continue_approach_step']:
                    reasons=[]
                    if len(outside_evidence)<gate['min_outside_exposures']:
                        reasons.append('INSUFFICIENT_STAGED_OUTSIDE_EXPOSURES')
                    if any(any(r['available'].values()) for r in outside_evidence):
                        reasons.append('PUBLISHED_USABLE_RESULT_DURING_STAGED_OUTSIDE_HOLD')
                    if recovered_anchor is None:
                        reasons.append('NO_NEW_QUALIFIED_RETURN_HOLD_ANCHOR')
                    if len(post_anchor_updates)<gate['min_post_anchor_m3_updates']:
                        reasons.append('INSUFFICIENT_CURRENT_POST_ANCHOR_UPDATES')
                    write_new(out/'reappearance_continuation.json',dict(status='PASS' if not reasons else 'BLOCKED',
                        reasons=reasons,source_step=source_step+cur_step,time_s=float(data.time),
                        outside_observations=outside_evidence,new_anchor=recovered_anchor,
                        post_anchor_updates=post_anchor_updates,used_geometry_or_truth_as_vision_input=False,
                        modified_quality_states=False,guard_applies_before_first_approach_reference=True))
                    need(not reasons,'REAPPEARANCE_STAGE_BLOCKED:'+'|'.join(reasons))
                q0,v0,previous = data.qpos.copy(),data.qvel.copy(),float(data.time)
                ctrl0 = data.ctrl.copy()
                decision_source = source_step + cur_step
                reference_index = min(cur_step,budget['approach_steps'])
                if cur_step < budget['approach_steps']:
                    live_phase=samples[cur_step]['phase']
                    expected_previous=packet[max(cur_step-1,0)]
                    expected=packet[cur_step]
                else:
                    if cur_step == budget['approach_steps']:
                        runtime.arrived(evaluate_arrival(np,data,qa,va,mj,model,closure,last_row,held_arm), ctrl0,
                                        decision_source, previous)
                    live_phase='post_stop_observe' if runtime.latched else 'finite_closure'
                    expected_previous=runtime.last_applied
                    expected=runtime.select(held_arm,ctrl0,decision_source,previous)
                    if runtime.finished_before_write:
                        break
                    if runtime.latched:
                        live_phase='post_stop_observe'
                need(b64_equal(np,ctrl0,expected_previous) and command_legal(np,expected,bounds) and
                     (b64_equal(np,expected[-2:],source_ctrl[-2:]) if cur_step<budget['approach_steps']
                      else b64_equal(np,expected[:6],held_arm)), 'CONTACT_PREWRITE_INVARIANT')
                began=time.monotonic()
                writes += 1
                write_reference(owner,model,data,jid,aid,expected)
                controller_s += time.monotonic()-began
                changes += int(not b64_equal(np,ctrl0,data.ctrl))
                any_finger_reference_change |= not b64_equal(np,data.ctrl[-2:],source_ctrl[-2:])
                position_unchanged=b64_equal(np,q0,data.qpos)
                velocity_unchanged=b64_equal(np,v0,data.qvel)
                time_unchanged=data.time==previous
                exact_written=b64_equal(np,data.ctrl,expected)
                if cur_step==0:
                    first_matches=b64_equal(np,data.ctrl,source_ctrl)
                    write_new(out/'first_actual_reference_write.json',dict(
                        status='PASS' if first_matches and position_unchanged and velocity_unchanged and time_unchanged and exact_written else 'BLOCKED',
                        pid=os.getpid(),run_id=run_id,source_step=source_step,source_time_s=initial_time_s,monotonic_ns=time.monotonic_ns(),
                        preflight=reference(ready_receipt),same_process_preflight=True,first_ctrl_call_returned=True,
                        actual_ctrl_write_calls=counters['ctrl_write_calls'],actual_mj_step_calls=counters['real_mj_step_calls'],
                        ctrl_before=crop(ctrl0),ctrl_written=crop(data.ctrl),reference_index=0,
                        exact_prior_reference=first_matches,exact_admitted_reference=exact_written,
                        actual_qpos_unchanged=position_unchanged,actual_qvel_unchanged=velocity_unchanged,
                        source_time_unchanged=time_unchanged))
                    need(first_matches,'OBS_FIRST_ACTUAL_WRITE_DISCONTINUITY')
                need(exact_written and position_unchanged and velocity_unchanged and time_unchanged,'OBS_POSTWRITE_INVARIANT')
                if cur_step >= budget['approach_steps']:
                    runtime.written(data.ctrl,decision_source,previous)
                stop_check()
                applied_index = reference_index
                began_ns = time.monotonic_ns()
                try:
                    step_engine(mj,model,data)
                except BaseException:
                    record_next_integration(began_ns,decision_source+1,'STARTED_STEP_RAISED')
                    raise
                step_wall = (time.monotonic_ns()-began_ns)/1e9
                record_next_integration(began_ns,decision_source+1,'STARTED_AND_RETURNED')
                physics_s += step_wall
                cur_step += 1
                progress = time.monotonic()
                check_finite()
                began = time.monotonic()
                warnings = owner._numerical_instability_events(data)
                mj.mj_forward(model,data)
                check_finite()
                current=row(applied_index,previous,step_wall,command=expected)
                forward_and_guard_s += time.monotonic()-began
                current['mj_step_wall_s'] = step_wall
                current['native_warnings_before_forward'] = warnings
                if warnings and not current['guard_failure']:
                    current['guard_failure']='MUJOCO_NUMERICAL_INSTABILITY'
                    current['runtime_guard_status']='STOP'
                emit(stream,current)
                last_row=current
                if current['guard_failure']:
                    raise RuntimeError(current['guard_failure'])
                last_checked=snapshot()
                if cur_step in refs:
                    label=refs[cur_step] if refs[cur_step]!='end' else 'approach_arrival'
                    filename=out/(label+'_snapshot.json')
                    write_new(filename,last_checked)
                    saved[label]=reference(filename)
                runtime.feedback_and_tactile(current)
                observation=acquire()
                runtime.after_step(current,observation)
                if runtime.done:
                    break
                stop_check()
            result=runtime.termination_status()
            need(cur_step>=budget['approach_steps'] and cur_step<=budget['max_steps'],
                 'CONTACT_TERMINAL_BOUND_FAILED')
            if runtime.latched:
                need(b64_equal(np,data.ctrl,runtime.last_applied), 'CONTACT_TERMINAL_REFERENCE_MISMATCH')
        except Exception as err:
            result='OBSERVATION_GUARD_OR_CAPTURE_STOP'
            failure=f'{type(err).__name__}: {err}'
            write_new(out/'runtime_exception.json',dict(
                stage=acquisition_stage,pid=os.getpid(),run_id=run_id,source_step=source_step+cur_step,
                error_type=type(err).__name__,error=str(err),traceback=traceback.format_exc(),**counters))
            write_new(out/'last_verified_before_stop.json',last_checked)
            if _finite(data,np):
                write_new(out/'stopped_snapshot.json',snapshot())
        finally:
            running_completed=time.monotonic() if running_started is not None else None
            if next_integration_log is not None:
                record_next_integration(status='NO_LATER_STEP_GUARD_STOP' if failure else 'NO_LATER_STEP_RUN_TERMINATED')
                next_integration_log.close()
            runtime.close()
            if _finite(data,np) and 'end' not in saved:
                write_new(out/'end_snapshot.json',snapshot())
                saved['end']=reference(out/'end_snapshot.json')
            if vision is not None:
                began=time.monotonic()
                try:
                    vision.close()
                except Exception as err:
                    # Keep the primary failure and the original close traceback.
                    write_new(out/'vision_close_error.json',dict(error=f'{type(err).__name__}: {err}',
                        traceback=traceback.format_exc(),pid=os.getpid(),run_id=run_id,**counters))
                close_s=time.monotonic()-began
            final_archive_started=time.monotonic()

    camera_start=np.asarray(first['camera_world_pos_m'])
    motion_begin=next(i for i,r in enumerate(samples) if r['phase']=='motion')
    initial_end=next(i for i,r in enumerate(samples) if r['phase']=='transition')
    motion_end=next(i for i,r in enumerate(samples) if r['phase']=='terminal_hold')
    def position_delta(end,start):
        return float(np.linalg.norm(np.asarray(end)-np.asarray(start)))
    def rotation_delta(end,start):
        theta=(np.trace(np.asarray(end)@np.asarray(start).T)-1)/2
        return math.acos(float(np.clip(theta,-1,1)))

    camera_end=last_row['camera_world_pos_m']
    now=time.monotonic()
    timing=dict(bootstrap_to_worker_entry_s=entered_ns/1e9-started,vision_model_and_render_initialization_s=vision_init_s,
                warmup_s=warmup_s,same_process_zero_step_preflight_s=preflight_s,sequence_reset_s=reset_s,
                physics_step_s=physics_s,reference_writes_s=controller_s,forward_and_guard_s=forward_and_guard_s,
                serialization_s=serialization_s,synchronous_visual_wall_s=waiting_s,
                formal_run_wall_s=None if running_started is None else running_completed-running_started,
                vision_close_and_seal_s=close_s,final_worker_summary_preparation_s=now-final_archive_started,
                total_worker_wall_s=now-started)
    write_new(out/'observation_result.json',dict(status=result,termination_reason=failure or result,
        terminal_source_step=source_step+cur_step,terminal_simulation_time_s=float(data.time),
        elapsed_simulation_s=elapsed(),new_mj_steps=cur_step,real_mj_step_calls=counters['real_mj_step_calls'],
        ctrl_write_calls=counters['ctrl_write_calls'],ctrl_values_changed=changes,first_command_matches_last_applied=first_matches,
        same_process_preflight=reference(ready_receipt) if ready_receipt is not None and ready_receipt.is_file() else None,
        runtime_anchor_gate=reference(out/'formal_first_anchor_gate.json') if (out/'formal_first_anchor_gate.json').is_file() else None,
        fresh_runtime_anchor=runtime_anchor,actual_physical_trials=int(counters['real_mj_step_calls']>0),
        zero_integration_attempt=counters['real_mj_step_calls']==0,
        execution_pid=os.getpid(),terminal_execution_stage=acquisition_stage,
        first_actual_reference_write=reference(out/'first_actual_reference_write.json') if (out/'first_actual_reference_write.json').is_file() else None,
        runtime_exception=reference(out/'runtime_exception.json') if (out/'runtime_exception.json').is_file() else None,
        finger_reference_changed=any_finger_reference_change,complete_admitted_sequence=not failure,
        trial_count=int(counters['real_mj_step_calls']>0),contact_runtime=runtime.summary(),
        closure_budget=budget,
        commanded_references=reference(root/p['reference_trajectory']['path']),
        snapshot_index=saved,trajectory=reference(trace_path),physical_component_completed=not failure,
        actual_camera_net_translation_m=position_delta(camera_end,camera_start),
        actual_camera_net_rotation_rad=rotation_delta(last_row['camera_world_rotation_3x3'],first['camera_world_rotation_3x3']),
        frozen_phase_boundaries=dict(first_transition_step=initial_end,motion_begin_step=motion_begin,terminal_hold_begin_step=motion_end),
        complete_visual_capture_calls=visual_count,vision_lockstep=True,wall_timing=timing,
        target_active_support_end=last_row['active_support'],last_feedback=last_row,
        arm_approach_completed=cur_step>=budget['approach_steps'],
        original_worker_step_owner=True,reference_writes_in_observation_mode=True,
        independent_source_group=True,formal_m0_m6='HOLD',**scope))
    return int(failure is not None)
