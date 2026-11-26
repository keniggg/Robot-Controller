"""Execute one reviewed noncontact reference schedule through the original worker."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import time
import xml.etree.ElementTree as ET

from .research_control_handoff import (
    COLLISION_MODEL, GROUP, GUARD_LIMITS, HISTORICAL_FIXTURE, NAMES, SUPPORT,
    b64_equal, command_legal, crop, feedback_legal, need,
)

PARENT_RUN = 'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf_hold'
PARENT_SNAPSHOT_SHA = 'ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'
STEP = 228
START_TIME = .45600000000000035
DT = .002
PHASES = ('initial_observe', 'transition', 'motion', 'terminal_hold')
CAMERA = 'unknown_rgbd'


def parse_options(argv):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument('--research-observation-pilot', type=Path, required=True)
    p.add_argument('--observation-run-id', required=True)
    p.add_argument('--research-observation-pilot-check-only', action='store_true')
    args = p.parse_args(argv)
    need(re.fullmatch(r'[A-Za-z0-9_.-]{1,160}', args.observation_run_id) is not None,
         'OBS_RUN_ID_INVALID')
    return args


def sampled_schedule(np, trajectory, admission, source, bounds, ref_sha, parent_sha):
    """Check the exact reference bytes bound by the native admission, plus units and timing."""
    need(admission['status'] == 'PASS' and admission['reference_sha256'] == ref_sha and
         admission['source_sha256'] == parent_sha == PARENT_SNAPSHOT_SHA and
         admission['model_sha256'] == COLLISION_MODEL and
         admission['source_step'] == STEP and admission['source_time_s'] == START_TIME and
         all(admission[k] is True for k in ('original_native_planned', 'original_native_retimed',
             'post_transition_dense_fcl_pass', 'all_reference_fcl_valid')) and
         admission['native_trajectory_duration_s'] > 0,
         'OBS_NATIVE_ADMISSION_MISMATCH')
    samples = trajectory['samples']
    need(5 <= len(samples) <= 5001 and admission['checked_reference_count'] == len(samples) and
         trajectory['dt_s'] == DT and tuple(trajectory['joint_names']) == NAMES[:6] and
         tuple(trajectory['fixed_finger_ctrl_m']) == (-.025, .025) and
         trajectory['source_group_id'] == GROUP and trajectory['continuation_of'] == PARENT_RUN,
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


def run(argv, *, step_engine, write_reference, check_stop_deadline):
    from .a_dynamic_model import load_engine
    from .cad_aperture import CadAperture
    from .evidence import reference, sha256_file, write_new
    from .research_carton_characterization import Capture, angle
    from .research_carton_settling import _audit_pair, _check_platform, _finite, _row
    from .research_fixed_fixture import validate_static_geometry
    from .trajectory_component import motion_contact_failure

    opts = parse_options(argv)
    cfg = opts.research_observation_pilot.resolve(strict=True)
    root = cfg.parent.parent
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True)
    phase_name = 'preflight' if opts.research_observation_pilot_check_only else 'physical'
    need(os.environ.get('INTEGRATED_SANDBOX') == '1' and cfg.parent == root/'configs'
         and out == root/'raw'/phase_name, 'OBS_REQUIRES_ORIGINAL_ISOLATION_IN_NEW_VERSION')
    run_id = opts.observation_run_id
    p = json.loads(cfg.read_bytes())
    need(p['kind'] == 'source1562_noncontact_observation_pilot' and p['source_step'] == STEP and
         p['initial_simulation_time_s'] == START_TIME and p['source_group_id'] == GROUP and
         p['continuation_of'] == PARENT_RUN and p['hardware_connected'] is False and
         p['trial_count_max'] == 1 and p['target_continuation'] == SUPPORT and
         p['camera_name'] == CAMERA and not p['production_motion_authority'],
         'OBS_POLICY_SCOPE')
    budget = p['budget']
    need(budget['dt_s'] == DT and 0 < budget['max_steps'] <= 5000 and
         math.isfinite(budget['wall_limit_s']) and budget['wall_limit_s'] > 0,
         'OBS_BUDGET_INVALID')
    started = time.monotonic()
    deadline = started + budget['wall_limit_s']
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
    parent = read(p['source_hold_result'])
    prior_acceptance = read(p['source_hold_acceptance'])
    reference_list = read(p['last_applied_reference'])
    fixture_path = locked(p['historical_fixture'])
    fixture = json.loads(fixture_path.read_bytes())
    settle_receipt = read(p['settle_geometry_receipt'])
    original = read(p['settling_policy'])
    geometry = locked(p['carton_geometry_profile'])
    nominal = read(p['source_initial_configuration'])
    trajectory = read(p['reference_trajectory'])
    admission = read(p['native_admission'])
    vcfg = locked(p['vision_config'])
    preview = locked(p['vision_preview_receipt'])
    need(json.loads(preview.read_bytes())['status'] == 'PREVIEW_COMPLETE', 'OBS_STATIC_RGBD_PREVIEW_REQUIRED')
    need(p['model']['sha256'] == COLLISION_MODEL and p['source_snapshot']['sha256'] == PARENT_SNAPSHOT_SHA and
         p['historical_fixture']['sha256'] == HISTORICAL_FIXTURE and
         fixture['scope'] == 'synthetic_simulation_only' and fixture['allowed_pair'] == ['base_link','observed_support'] and
         fixture['model']['sha256'] == COLLISION_MODEL,
         'OBS_FROZEN_MODEL_OR_MOUNT_IDENTITY')
    need({Path(v.attrib['file']).name for v in ET.parse(model_path).findall('.//*[@file]')} ==
         {locked(a).name for a in p['model_assets']}, 'OBS_MODEL_ASSET_MISMATCH')
    old_terminal = parent['terminal_feedback']
    need(source['run_id'] == parent['run_id'] == PARENT_RUN and source['source_step'] == parent['source_step'] == STEP and
         source['simulation_time_s'] == parent['simulation_time_s'] == START_TIME and
         source['source_group_id'] == parent['source_group_id'] == GROUP and
         source['model_sha256'] == parent['model_sha256'] == COLLISION_MODEL and
         parent['snapshots']['end']['sha256'] == PARENT_SNAPSHOT_SHA and
         parent['status'] == 'HOLD_STATIONARY_WINDOW_COMPLETE' and parent['next_planning_start_qualified'] and
         prior_acceptance['acceptance']['NEXT_PLANNING_START']['snapshot']['sha256'] == PARENT_SNAPSHOT_SHA and
         prior_acceptance['acceptance']['NEXT_PLANNING_START']['status'] == 'PASS' and
         not source['is_independent_source_group'] and not parent['execution_authority'],
         'OBS_CONTROL_HANDOFF_SOURCE_MISMATCH')
    need(original['model']['sha256'] == COLLISION_MODEL and original['robot_limits'] == GUARD_LIMITS and
         original['dt_s'] == DT and original['individual_step_wall_limit_s'] == budget['step_wall_limit_s'] and
         original['inherited_progress_watchdog_s'] == budget['progress_watchdog_s'],
         'OBS_ARCHIVED_RUNTIME_GUARD_CHANGED')
    if phase_name == 'physical':
        pre_path = root/'raw/preflight/observation_preflight.json'
        preflight = json.loads(pre_path.read_bytes())
        iso = json.loads((pre_path.parent/'isolation_result.json').read_bytes())
        need(preflight['status'] == 'OBSERVATION_PREFLIGHT_PASS' and preflight['policy']['sha256'] == sha256_file(cfg) and
             preflight['new_mj_steps'] == preflight['ctrl_write_calls'] == 0 and iso['passed'] and
             iso['sandbox']['private_namespace_verified'] and not iso['seccomp']['network_syscalls_permitted'] and
             not any(iso[k] for k in ('boundary_attempts','source_changed','import_violations')),
             'OBS_PREFLIGHT_REQUIRED')
    if phase_name == 'physical':
        from .observation_pilot_vision import prepare_vision_runtime
        prepare_vision_runtime(vcfg)
    mj, np, engine = load_engine()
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
    frozen_refs = reference_list['control_reference']
    need(b64_equal(np, source_ctrl, frozen_refs), 'OBS_OLD_APPLIED_REFERENCE_MISMATCH')
    samples, packet, checkpoints = sampled_schedule(np, trajectory, admission, source, bounds,
        p['reference_trajectory']['sha256'], p['source_snapshot']['sha256'])
    need(len(samples)-1 == budget['max_steps'], 'OBS_FROZEN_BUDGET_TRAJECTORY_MISMATCH')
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
        return dict(run_id=run_id,source_run_id=PARENT_RUN,continuation_of=PARENT_RUN,source_group_id=GROUP,
            is_independent_source_group=False,model_sha256=COLLISION_MODEL,state_spec=int(spec),step=cur_step,
            source_step=STEP+cur_step,simulated_seconds=float(data.time),simulation_time_s=float(data.time),
            source_time_s=START_TIME,elapsed_simulation_s=float(data.time)-START_TIME,monotonic_ns=time.monotonic_ns(),
            camera_name=CAMERA,camera_id=int(camera),camera_world_pos_m=crop(data.cam_xpos[camera]),
            camera_world_rotation_3x3=data.cam_xmat[camera].reshape(3,3).tolist(),phase=samples[cur_step]['phase'])

    def named(a):
        return dict(zip(NAMES,crop(a)))

    def snapshot():
        return dict(state=crop(integration_state()),qpos=crop(data.qpos),qvel=crop(data.qvel),ctrl=crop(data.ctrl),
            robot_named_qpos=named(data.qpos[qa]),robot_named_qvel=named(data.qvel[va]),world_objects=world_objects(),
            carton_free_qpos=crop(data.qpos[tq:tq+7]),carton_free_qvel=crop(data.qvel[tv:tv+6]),**identity())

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
    # Solved force is a derived measurement recomputed by mj_forward on the
    # restored state. Qualification uses the actual original support guard above.
    source_force=float(old_terminal['support_force_up_n'])
    restored_force=float(first['support_force_up_n'])
    write_new(out/'restored_support_comparison.json',dict(
        source_solved_force_up_n=source_force,restored_solved_force_up_n=restored_force,
        difference_n=restored_force-source_force,source_time_s=START_TIME,
        identity_fields=('target_pos_m','target_quaternion_wxyz','support_penetration_m'),
        current_support_guard='PASS',current_active_support=True,
        scope='recomputed force under inherited support guard; previous force retained for comparison'))
    start_snapshot = out/'start_snapshot.json'
    write_new(start_snapshot,snapshot())
    scope = dict(run_id=run_id,continuation_of=PARENT_RUN,source_group_id=GROUP,
        source_step=STEP,source_time_s=START_TIME,model_sha256=COLLISION_MODEL,policy=reference(cfg),
        source_snapshot=p['source_snapshot'],native_admission=p['native_admission'],reference_trajectory=p['reference_trajectory'],
        initial_actual_snapshot=reference(start_snapshot),recovered_full_state_bit_exact=True,
        restore_verification=reference(out/'restore_verification.json'),actuator_command_owner='original a_physics_worker backend',
        ref0_bit_exact=True,fixed_finger_ctrl_m=crop(source_ctrl[-2:]),visual_preview=reference(preview),
        normal_trajectory_planner_invocations_inside_worker=0,hardware_connected=False,production_motion_authority=False)
    if phase_name == 'preflight':
        write_new(out/'observation_preflight.json',dict(status='OBSERVATION_PREFLIGHT_PASS',new_mj_steps=0,
            ctrl_write_calls=0,last_applied_reference=crop(source_ctrl),budget=budget,checkpoints=checkpoints,**scope))
        return 0


    from .observation_pilot_vision import ObservationVision

    def elapsed():
        return float(data.time)-START_TIME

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

    def emit(log, payload):
        nonlocal serialization_s
        began = time.monotonic()
        log.write(json.dumps(payload, separators=(',',':'), allow_nan=False)+'\n')
        log.flush()
        serialization_s += time.monotonic()-began

    def acquire():
        nonlocal waiting_s, visual_count
        if not vision.due(cur_step):
            return
        stop_check()
        copy = snapshot()
        state_before = integration_state()
        began = time.monotonic()
        try:
            vision.capture(copy['state'], copy['source_step'], copy['simulation_time_s'], copy['phase'])
            visual_count += 1
        finally:
            waiting_s += time.monotonic()-began
        need(b64_equal(np,state_before,integration_state()), 'OBS_ACQUISITION_ALTERED_WORKER_STATE')
        stop_check()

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
            # Locked-step preview/collector uses independent MjData. The original
            # worker waits here and records spent wall time without advancing simulation.
            vision = ObservationVision(out,run_id,model_path,vcfg,mj)
            acquire()
            progress = time.monotonic()
            while cur_step < budget['max_steps']:
                stop_check()
                need(time.monotonic()-progress <= budget['progress_watchdog_s'],'OBS_PHYSICAL_PROGRESS_WATCHDOG')
                expected_time = samples[cur_step]['elapsed_simulation_s']
                need(abs(elapsed()-expected_time) < 1e-10,'OBS_EXECUTION_LOCAL_CLOCK_MISMATCH')
                q0,v0,previous = data.qpos.copy(),data.qvel.copy(),float(data.time)
                ctrl0 = data.ctrl.copy()
                expected_previous = packet[max(cur_step-1,0)]
                expected = packet[cur_step]
                need(b64_equal(np,ctrl0,expected_previous) and command_legal(np,expected,bounds) and
                     b64_equal(np,expected[-2:],source_ctrl[-2:]), 'OBS_PREWRITE_INVARIANT')
                began=time.monotonic()
                writes += 1
                write_reference(owner,model,data,jid,aid,expected)
                controller_s += time.monotonic()-began
                changes += int(not b64_equal(np,ctrl0,data.ctrl))
                need(b64_equal(np,data.ctrl,expected) and b64_equal(np,q0,data.qpos)
                     and b64_equal(np,v0,data.qvel) and data.time==previous,'OBS_POSTWRITE_INVARIANT')
                if cur_step == 0:
                    first_matches = b64_equal(np,data.ctrl,source_ctrl)
                    need(first_matches,'OBS_FIRST_ACTUAL_WRITE_DISCONTINUITY')
                stop_check()
                applied_index = cur_step
                began = time.monotonic()
                step_engine(mj,model,data)
                step_wall = time.monotonic()-began
                physics_s += step_wall
                cur_step += 1
                progress = time.monotonic()
                check_finite()
                began = time.monotonic()
                warnings = owner._numerical_instability_events(data)
                mj.mj_forward(model,data)
                check_finite()
                current=row(applied_index,previous,step_wall)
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
                    label=refs[cur_step]
                    filename=out/(label+'_snapshot.json')
                    write_new(filename,last_checked)
                    saved[label]=reference(filename)
                acquire()
                stop_check()
            need(cur_step==checkpoints['end'] and
                 b64_equal(np,data.ctrl,packet[-1]),'OBS_TERMINAL_REFERENCE_MISMATCH')
        except Exception as err:
            result='OBSERVATION_GUARD_OR_CAPTURE_STOP'
            failure=f'{type(err).__name__}: {err}'
            write_new(out/'last_verified_before_stop.json',last_checked)
            if _finite(data,np):
                write_new(out/'stopped_snapshot.json',snapshot())
        finally:
            if vision is not None:
                began = time.monotonic()
                try:
                    vision.close()
                except Exception as err:
                    # Preserve any primary motion/safety failure. Vision closure
                    # gets its own receipt and does not rewrite physical outcome.
                    write_new(out/'vision_close_error.json',dict(error=f'{type(err).__name__}: {err}'))
                waiting_s += time.monotonic()-began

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
    timing=dict(physics_step_s=physics_s,reference_writes_s=controller_s,
                forward_and_guard_s=forward_and_guard_s,serialization_s=serialization_s,
                synchronous_visual_wall_s=waiting_s,total_worker_wall_s=time.monotonic()-started)
    write_new(out/'observation_result.json',dict(status=result,termination_reason=failure or result,
        terminal_source_step=STEP+cur_step,terminal_simulation_time_s=float(data.time),
        elapsed_simulation_s=elapsed(),new_mj_steps=cur_step,real_mj_step_calls=cur_step,
        ctrl_write_calls=writes,ctrl_values_changed=changes,first_command_matches_last_applied=first_matches,
        finger_reference_changed=False,complete_admitted_sequence=not failure,trial_count=1,
        commanded_references=reference(root/p['reference_trajectory']['path']),
        snapshot_index=saved,trajectory=reference(trace_path),physical_component_completed=not failure,
        actual_camera_net_translation_m=position_delta(camera_end,camera_start),
        actual_camera_net_rotation_rad=rotation_delta(last_row['camera_world_rotation_3x3'],first['camera_world_rotation_3x3']),
        frozen_phase_boundaries=dict(first_transition_step=initial_end,motion_begin_step=motion_begin,terminal_hold_begin_step=motion_end),
        complete_visual_capture_calls=visual_count,vision_lockstep=True,wall_timing=timing,
        target_active_support_end=last_row['active_support'],last_feedback=last_row,
        original_worker_step_owner=True,reference_writes_in_observation_mode=True,
        independent_source_group=False,formal_m0_m6='HOLD',**scope))
    return int(failure is not None)
