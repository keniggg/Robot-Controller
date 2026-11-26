"""Independent check of a real characterized endpoint; no integration or authority.

Installed alongside the archived worker only in the independent research copy.
The characterization implementation supplies the same bounded-sample checker
it used for all original samples. Missing checker or evidence is a rejection.
"""
import json
import math
from pathlib import Path

from .evidence import checked_path, read_json, reference, write_new
from .research_carton_settling import _audit_pair, _finite, _row
from . import research_carton_scene, research_fixed_fixture


DT_S = .002
MIN_SAMPLES = 101
V_MAX_M_S = .00125
W_MAX_RAD_S = .03030029084417448
WINDOW_POSITION_DIAMETER_M = V_MAX_M_S * DT_S * (MIN_SAMPLES - 1)
WINDOW_ROTATION_DIAMETER_RAD = W_MAX_RAD_S * DT_S * (MIN_SAMPLES - 1)
CLOCK_FLOAT_TOL_S = 1e-12
DISTANCE_FLOAT_TOL_M = 1e-12
ANGLE_FLOAT_TOL_RAD = 1e-12


def _valid_stationary_row(row, original_collision_guard):
    pairs = row['all_pairs']
    active = tuple(p for p in row['support_contacts']
                   if p['active'] and p['efc_address'] >= 0 and p['support_force_up_n'] > 0.)
    return (
        row['stable_sample'] is True and not row.get('guard_failure')
        and row['active_support'] is True and bool(active)
        and math.isfinite(row['support_force_up_n']) and row['support_force_up_n'] > 0.
        and 0. <= row['linear_speed_m_s'] <= V_MAX_M_S
        and 0. <= row['angular_speed_rad_s'] <= W_MAX_RAD_S
        and not any(row['warning_counts']) and not row['unexpected_pairs']
        and original_collision_guard(pairs) is None
        and len(row['support_contacts']) == sum(bool(p['target_support']) for p in pairs)
    )


def _orientation_distance(q, r, np):
    q, r = np.asarray(q), np.asarray(r)
    if q.shape != (4,) or r.shape != (4,) or not np.isfinite(q).all() or not np.isfinite(r).all():
        raise ValueError('POST_SETTLE_NONFINITE_WINDOW_ORIENTATION')
    if (abs(np.linalg.norm(q) - 1.) > 1e-10
            or abs(np.linalg.norm(r) - 1.) > 1e-10):
        raise ValueError('POST_SETTLE_NONUNIT_WINDOW_ORIENTATION')
    if float(q @ r) < 0.:
        q = -q
    return 4. * math.atan2(float(np.linalg.norm(q - r)), float(np.linalg.norm(q + r)))


def _window(array, original_collision_guard, np):
    if len(array) != MIN_SAMPLES:
        raise ValueError('POST_SETTLE_WINDOW_LENGTH_INVALID')
    step, time = array[0]['step'], array[0]['simulated_seconds']
    if type(step) is not int or step < 1 or not math.isfinite(time):
        raise ValueError('POST_SETTLE_WINDOW_CLOCK_INVALID')
    for i, row in enumerate(array):
        if (row['step'] != step + i or not math.isfinite(row['simulated_seconds'])
                or abs(row['simulated_seconds'] - time - i * DT_S) > CLOCK_FLOAT_TOL_S):
            raise ValueError('POST_SETTLE_WINDOW_CLOCK_INVALID')
        if not _valid_stationary_row(row, original_collision_guard):
            raise ValueError('POST_SETTLE_WINDOW_SAMPLE_UNQUALIFIED')
    xyz = np.asarray([row['target_pos_m'] for row in array], dtype=float)
    if xyz.shape != (MIN_SAMPLES, 3) or not np.isfinite(xyz).all():
        raise ValueError('POST_SETTLE_NONFINITE_WINDOW_POSITION')
    diameter = float(np.max(np.linalg.norm(xyz[:, None, :] - xyz[None, :, :], axis=-1)))
    rotations = [row['target_quaternion_wxyz'] for row in array]
    angle = max(_orientation_distance(x, y, np)
                for i, x in enumerate(rotations) for y in rotations[i:])
    if diameter > WINDOW_POSITION_DIAMETER_M + DISTANCE_FLOAT_TOL_M:
        raise ValueError('POST_SETTLE_WINDOW_POSITION_DRIFT')
    if angle > WINDOW_ROTATION_DIAMETER_RAD + ANGLE_FLOAT_TOL_RAD:
        raise ValueError('POST_SETTLE_WINDOW_ROTATION_DRIFT')
    return dict(start_step=step, end_step=array[-1]['step'], samples=len(array),
                duration_s=array[-1]['simulated_seconds'] - time,
                position_diameter_m=diameter, rotation_diameter_rad=angle,
                position_diameter_cap_m=WINDOW_POSITION_DIAMETER_M,
                rotation_diameter_cap_rad=WINDOW_ROTATION_DIAMETER_RAD,
                basis='integrated diagnostic speed budget at original sample clock; not a mechanical certification')


def reconstruct(context, args, contacts, aperture, motion_contact_failure, data, *,
                load_policy, recheck_characterization_sample):
    """Called after normal model loading and nominal reset by a fresh audit worker.

    load_policy(args, context, checked_path(snapshot['policy'])) must validate
    frozen policy and all compiled-model/source bindings.
    recheck_characterization_sample(context, data, r, elapsed_s, previous_time,
                                   baseline, policy, original_collision_guard)
    must return None only for a sample satisfying the actual original parallel
    protections and the frozen characterization geometry/energy envelope.
    """
    output = context['scene'].parent
    mj, m, np = context['mj'], context['model'], context['np']
    receipt = dict(schema=1, status='POST_SETTLE_REVALIDATION_BLOCKED', passed=False,
                   scope='isolated restored-state audit; no planning or admission',
                   restore_import_completed=False, post_settle_qualification=False, original_guard=None,
                   new_physical_steps=0, new_fcl_queries=0, execution_authority=False,
                   model_sha256=context['manifest']['model_sha256'])
    try:
        src = Path(args.research_carton_settled_initial).resolve(strict=True)
        snapshot = read_json(reference(src))
        result = read_json(reference(src.parent / 'settling_result.json'))
        receipt.update(snapshot=reference(src), source_run_id=snapshot['source_run_id'],
                       source_step=snapshot['source_step'], source_simulated_seconds=snapshot['source_simulated_seconds'])
        spec = int(mj.mjtState.mjSTATE_INTEGRATION)
        if (src.name != 'physically_settled_initial_state.json' or
                snapshot['kind'] != 'physically_settled_initial_state'
                or snapshot['passed'] is not True or result['passed'] is not True
                or snapshot.get('mode') != 'SETTLING_CHARACTERIZATION'
                or snapshot.get('characterization_profile') != reference(args.research_carton_characterization_profile)
                or result.get('characterization_profile') != snapshot['characterization_profile']
                or snapshot['state_spec'] != spec
                or int(context['spec']) != spec or result['snapshot'] != reference(src)
                or result['trajectory'] != snapshot['source_trajectory']
                or result['policy'] != snapshot['policy']
                or result.get('guard_failure') or result['original_worker_formal_trial'] is not False
                or result['real_motion_authorized'] is not False
                or snapshot['model_sha256'] != receipt['model_sha256']
                or snapshot['fixture'] != reference(args.research_fixed_fixture_contract)
                or snapshot['scene'] != context['research_fixed_fixture']['scene']
                or snapshot['original_initial'] != reference(args.initial_scene)
                or m.opt.timestep != DT_S
                or type(snapshot['source_step']) is not int or not 1 <= snapshot['source_step'] <= 500):
            raise ValueError('POST_SETTLE_SOURCE_IDENTITY_MISMATCH')
        policy = load_policy(args, context, checked_path(snapshot['policy']))
        trajectory = checked_path(snapshot['source_trajectory'])
        if trajectory.parent != src.parent or trajectory.name != 'trajectory.jsonl':
            raise ValueError('POST_SETTLE_TRAJECTORY_DIRECTORY_MISMATCH')
        trace = [json.loads(line) for line in trajectory.read_text().splitlines()]
        if not trace or len(trace) != snapshot['source_step'] + 1:
            raise ValueError('POST_SETTLE_TRACE_STEP_COUNT_MISMATCH')
        if (trace[-1]['step'] != snapshot['source_step']
                or trace[-1]['simulated_seconds'] != snapshot['source_simulated_seconds']
                or result['steps'] != snapshot['source_step']
                or result['simulated_seconds'] != snapshot['source_simulated_seconds']
                or trace[0]['step'] != 0 or trace[0]['simulated_seconds'] != 0.
                or snapshot['stable_window_step_end'] != snapshot['source_step']
                or snapshot['stable_window_step_start'] > snapshot['source_step'] - MIN_SAMPLES + 1):
            raise ValueError('POST_SETTLE_SOURCE_TIMING_MISMATCH')
        for i, row in enumerate(trace):
            if (row['run_id'] != snapshot['source_run_id']
                    or row['source_group_id'] != snapshot['source_group_id']
                    or row['model_sha256'] != snapshot['model_sha256'] or row['step'] != i
                    or abs(row['simulated_seconds'] - i * DT_S) > CLOCK_FLOAT_TOL_S
                    or (i > 0 and row['monotonic_ns'] <= trace[i-1]['monotonic_ns'])):
                raise ValueError('POST_SETTLE_TRACE_IDENTITY_MISMATCH')
        window_rows = trace[-MIN_SAMPLES:]
        receipt['source_window'] = _window(window_rows, motion_contact_failure, np)
        target = context['target_id']
        baseline = dict(pos=data.xpos[target].copy(), quat=data.xquat[target].copy(),
                        ctrl=data.ctrl.copy(), targets=context['targets'].copy(),
                        mocap_pos=data.mocap_pos.copy(), mocap_quat=data.mocap_quat.copy())
        if (not np.array_equal(trace[0]['target_pos_m'], baseline['pos'])
                or not np.array_equal(trace[0]['target_quaternion_wxyz'], baseline['quat'])
                or not np.array_equal(trace[0]['actuator_position_reference'], baseline['ctrl'])):
            raise ValueError('POST_SETTLE_RESTORATION_NOMINAL_REFERENCE_MISMATCH')
        if (not np.array_equal(snapshot['ctrl'], baseline['ctrl'])
                or not np.array_equal(snapshot['ctrl'], trace[-1]['actuator_position_reference'])):
            raise ValueError('POST_SETTLE_ACTUATOR_REFERENCE_CHANGED')
        stored = np.asarray(snapshot['state'], dtype=float)
        if stored.shape != (mj.mj_stateSize(m, spec),) or not np.isfinite(stored).all():
            raise ValueError('POST_SETTLE_BAD_INTEGRATION_VECTOR')
        mj.mj_setState(m, data, stored, spec)
        actual = np.empty_like(stored)
        mj.mj_getState(m, data, actual, spec)
        if not np.array_equal(stored, actual) or data.time != snapshot['source_simulated_seconds']:
            raise ValueError('POST_SETTLE_INTEGRATION_VECTOR_RELOAD_MISMATCH')
        if np.any(data.xfrc_applied) or np.any(data.qfrc_applied):
            raise ValueError('POST_SETTLE_APPLIED_FORCE_FORBIDDEN')
        receipt['restore_import_completed'] = True
        receipt['source_time_preserved'] = float(data.time)
        receipt['full_integration_vector_exact_after_import'] = True
        retained = {k: getattr(data,k).copy() for k in ('qpos','qvel','act','ctrl','mocap_pos','mocap_quat')}
        if any(not np.array_equal(retained[k], snapshot[k]) for k in ('qpos','qvel','ctrl')):
            raise ValueError('POST_SETTLE_SNAPSHOT_COMPONENTS_DIVERGE')
        if 'act' in snapshot and not np.array_equal(retained['act'], snapshot['act']):
            raise ValueError('POST_SETTLE_ACT_SNAPSHOT_MISMATCH')
        mj.mj_forward(m, data)
        if (not _finite(data, np) or data.time != snapshot['source_simulated_seconds']
                or any(not np.array_equal(getattr(data,k), v) for k,v in retained.items())
                or np.any(data.xfrc_applied) or np.any(data.qfrc_applied)):
            raise ValueError('POST_SETTLE_FORWARD_CHANGED_PERSISTENT_STATE')
        receipt['persistent_state_exact_after_forward'] = True
        receipt['fixture_geometry'] = research_fixed_fixture.validate_static_geometry(context, data)
        roles = _audit_pair(context, data)
        pairs = contacts()
        actual_aperture = aperture()
        recomputed = _row(context, data, pairs, roles, -m.opt.gravity / np.linalg.norm(m.opt.gravity),
                          aperture, baseline, policy, snapshot['source_step'])
        guard_reason = recheck_characterization_sample(
            context, data, recomputed, 0., trace[-2]['simulated_seconds'],
            baseline, policy, motion_contact_failure)
        receipt['post_settle_running_guard_reason'] = guard_reason
        receipt['recomputed'] = recomputed
        try:
            research_carton_scene.check_initial(context, data, pairs, actual_aperture,
                                                motion_contact_failure, args)
            receipt['original_guard'] = dict(passed=True, reason=None, scope='cold start diagnostic only')
        except ValueError as error:
            receipt['original_guard'] = dict(passed=False, reason=str(error),
                                            scope='cold start diagnostic only; original clock preserved')
        receipt['original_support_subcondition_violated'] = any(p['distance_m'] < -1e-9 for p in recomputed['support_contacts'])
        recomputed.update(stable_sample=guard_reason is None, guard_failure=guard_reason)
        if guard_reason:
            raise ValueError('POST_SETTLE_RUNNING_GUARD_REJECTED: ' + guard_reason)
        current_xyz = np.asarray(recomputed['target_pos_m'])
        if (not np.array_equal(current_xyz, trace[-1]['target_pos_m'])
                or not np.array_equal(recomputed['target_quaternion_wxyz'], trace[-1]['target_quaternion_wxyz'])):
            raise ValueError('POST_SETTLE_WORLD_TARGET_POSE_CROSSCHECK_MISMATCH')
        receipt['recomputed_window'] = _window([*window_rows[:-1], recomputed], motion_contact_failure, np)
        target_geom = roles['target_obb']['geom_id']
        all_tf = np.eye(4)
        all_tf[:3,:3] = data.geom_xmat[target_geom].reshape(3,3)
        all_tf[:3,3] = data.geom_xpos[target_geom]
        q = data.qpos[m.jnt_qposadr[context['joints']]]
        native_projection = dict(left_finger_m=float(q[6]), right_finger_m=float(q[7]),
            mismatch_to_urdf_mimic_m=float(q[6]+q[7]), CAD_aperture_m=actual_aperture,
            state_matches_strict_urdf_mimic=bool(q[6] == -q[7]), arm_joint_positions_rad=q[:6].tolist(),
            diagnostic_target=dict(id='diagnostic_target', type='box',
                 size=(m.geom_size[target_geom]*2.).tolist(), transform=all_tf.reshape(-1).tolist()),
            permission=False)
        receipt.update(status='POST_SETTLE_REVALIDATION_PASS', passed=True, post_settle_qualification=True,
                       native_projection=native_projection)
    except (ValueError, TypeError, KeyError, OSError, RuntimeError) as error:
        receipt['failure'] = f'{type(error).__name__}: {error}'
    write_new(output / 'post_settle_revalidation.json', receipt)
    return 0 if receipt['passed'] else 1
