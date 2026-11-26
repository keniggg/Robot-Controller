"""Candidate-only exact replay of three frozen original physical tail steps.

Run only inside the parent's kernel-isolated physical-owner invocation. No
service, camera, graph, planner, motion search, retry or model change exists.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
EXPECTED = [('R1583', [124322, 124323, 124324]), ('R1628', [108936, 108937])]


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def checked(record, base):
    path = Path(record['path'])
    if not path.is_absolute():
        path = base / path
    require(sha(path) == record['sha256'], 'INPUT_HASH_MISMATCH: ' + str(path))
    return path


def read(record, base):
    return json.loads(checked(record, base).read_bytes())


def exact(actual, expected, path='value'):
    """Return first difference, preserving float sign bits; no tolerances."""
    if type(actual) is not type(expected):
        return dict(path=path, reason='type', actual_type=type(actual).__name__, expected_type=type(expected).__name__)
    if isinstance(actual, float):
        if struct.pack('!d', actual) != struct.pack('!d', expected):
            return dict(path=path, actual=actual, expected=expected, absolute_error=abs(actual - expected))
    elif isinstance(actual, dict):
        if actual.keys() != expected.keys():
            return dict(path=path, reason='keys', actual_keys=sorted(actual), expected_keys=sorted(expected))
        for key in actual:
            difference = exact(actual[key], expected[key], path + '.' + key)
            if difference:
                return difference
    elif isinstance(actual, list):
        if len(actual) != len(expected):
            return dict(path=path, reason='length', actual=len(actual), expected=len(expected))
        for index, (a, b) in enumerate(zip(actual, expected)):
            difference = exact(a, b, path + '[' + str(index) + ']')
            if difference:
                return difference
    elif actual != expected:
        return dict(path=path, actual=actual, expected=expected)
    return None


def execute(criteria_path, output):
    began = time.monotonic()
    deadline = began + 30.
    require(os.environ.get('INTEGRATED_SANDBOX') == '1', 'KERNEL_ISOLATION_REQUIRED')
    require(str(output.resolve()) == str(Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve()),
            'OUTPUT_MUST_BE_ISOLATED_RUN_OUTPUT')
    require(output.is_dir(), 'OUTPUT_DIRECTORY_REQUIRED')
    cfg = json.loads(criteria_path.read_bytes()); base = criteria_path.parent
    require(cfg['kind'] == 'recorded_tail_contact_replay' and cfg['prepared'] is True
            and cfg['execution_authorized'] is False, 'FROZEN_DIAGNOSTIC_REQUIRED')
    require(cfg['max_total_steps'] == 3 and cfg['max_wall_sec'] == 30
            and cfg['state_spec'] == 8191 and cfg['state_size'] == 140 and cfg['timestep_sec'] == .002,
            'FROZEN_SCOPE_DIFFERS')
    require(cfg['numeric_tolerance'] is None
            and cfg['comparison'] == 'exact_bytes_and_exact_recorded_measurements', 'NO_TOLERANCE_ALLOWED')
    require([(case['name'], case['source_steps']) for case in cfg['cases']] == EXPECTED, 'EXACT_CASES_REQUIRED')
    for binding in cfg['source_dependencies'] + cfg['native_runtime_files']:
        checked(binding, base)
    sys.path.insert(0, str(W)); sys.path.insert(0, str(W / 'tools'))
    from simulation_validation.a_dynamic_model import load_engine
    from simulation_validation.cad_aperture import CadAperture
    from simulation_validation.closure_world_evidence import ClosureWorldChecks
    from simulation_validation.closure_phase import loaded_opposed_contact
    mj, np, engine = load_engine()
    result = dict(schema=1, kind=cfg['kind'], candidate_diagnostic_only=True,
        criteria=dict(path=str(criteria_path), sha256=sha(criteria_path)),
        source=dict(path=str(Path(__file__).resolve()), sha256=sha(Path(__file__))),
        diagnostic_complete=False, baseline_reproduced=False, total_physical_steps=0,
        numeric_tolerance=None, complete_task_trials=0, simulation_phase_success=None,
        full_task_success=None, lift_tested=False, hardware_connected=False,
        physical_model_changed=False, source_clock_preserved=True, cases=[])
    try:
        for case in cfg['cases']:
            require(time.monotonic() < deadline, 'TOTAL_WALL_BUDGET')
            for binding in case['source_scene_files']:
                checked(binding, base)
            manifest = read(case['source_manifest'], base)
            configuration = read(case['source_configuration'], base)
            read(case['source_result'], base); read(case['source_publication_manifest'], base)
            final_original = read(case['original_final_closure'], base)['final_contact']
            raw_rows = checked(case['rows'], base).read_bytes().splitlines(keepends=True)
            require([hashlib.sha256(raw).hexdigest() for raw in raw_rows] == case['source_line_sha256'],
                    'SOURCE_ROW_HASH_DIFFERS')
            rows = [json.loads(raw) for raw in raw_rows]
            require([row['round_step'] for row in rows] == case['source_steps'], 'SOURCE_STEPS_DIFFER')
            require(all(row['real_mj_step_calls'] == row['round_step']
                        and row['run_id'] == manifest['run_id']
                        and row['model_sha256'] == manifest['model_sha256']
                        and row['hardware_connected'] is False and row['mode'] == 'live_mj_step'
                        and row['phase'] in ('COMPLIANT_CLOSE', 'HOLDING')
                        for row in rows), 'SOURCE_ROW_IDENTITY_DIFFERS')
            require(manifest['state_spec'] == 8191 and manifest['state_size'] == 140
                    and manifest['timestep_sec'] == .002 and manifest['mujoco_version'] == '3.2.3',
                    'ORIGINAL_LAYOUT_DIFFERS')
            require(configuration['closure_finger_tracking_policy'] == 'dynamic_closure_measurement_v1',
                    'ORIGINAL_FINGER_POLICY_DIFFERS')
            model = mj.MjModel.from_xml_path(str(checked(case['model'], base)))
            require(model.opt.timestep == .002 and mj.mj_stateSize(model, 8191) == 140
                    and (model.nq, model.nv, model.nu) == (15, 14, 8), 'COMPILED_LAYOUT_DIFFERS')
            names = ['Joint' + str(i) for i in range(1, 7)] + ['left_finger', 'right_finger']
            joints = np.array([mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name) for name in names])
            actuators = np.array([mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR, name + '_act') for name in names])
            require(np.all(joints >= 0) and np.all(actuators >= 0), 'ORIGINAL_JOINTS_MISSING')
            qadr, vadr = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
            body = lambda name: mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, name)
            palm, left, right, target, support = [body(name) for name in
                ('Link6', 'Link7', 'Link8', 'diagnostic_target', 'detected_support')]
            require(min(palm, left, right, target, support) >= 0, 'ORIGINAL_BODIES_MISSING')
            meshes = []
            for finger in (left, right):
                pieces = []
                for geom in range(model.ngeom):
                    if int(model.geom_bodyid[geom]) != finger or (not model.geom_contype[geom] and not model.geom_conaffinity[geom]):
                        continue
                    require(model.geom_type[geom] == mj.mjtGeom.mjGEOM_MESH, 'ORIGINAL_FINGER_MESH_REQUIRED')
                    mesh = int(model.geom_dataid[geom]); start = int(model.mesh_vertadr[mesh]); count = int(model.mesh_vertnum[mesh])
                    pieces.append((geom, model.mesh_vert[start:start + count].copy()))
                require(bool(pieces), 'MISSING_FINGER_GEOMETRY'); meshes.append(pieces)
            # The worker builds its exact CAD projection cache immediately
            # after the original reset. Use that recorded frame, not tail pose.
            initial_frame = read(case['initial_frames'], base)[0]
            require(initial_frame['run_id'] == manifest['run_id']
                    and initial_frame['model_sha256'] == manifest['model_sha256'], 'INITIAL_FRAME_IDENTITY_DIFFERS')
            initial_data = mj.MjData(model)
            mj.mj_setState(model, initial_data, np.asarray(initial_frame['state'], dtype=np.float64), 8191)
            mj.mj_forward(model, initial_data)
            aperture = CadAperture(mj, np, model, palm, [left, right], meshes, initial_data)
            data = mj.MjData(model); initial = np.asarray(rows[0]['state'], dtype=np.float64)
            require(initial.shape == (140,) and np.isfinite(initial).all(), 'INVALID_FULL_STATE')
            mj.mj_setState(model, data, initial, 8191)
            # Initialization only: fill derived fields, then restore exact
            # recorded integration values (including qacc_warmstart and time).
            mj.mj_forward(model, data); mj.mj_setState(model, data, initial, 8191)
            restored = np.empty(140); mj.mj_getState(model, data, restored, 8191)
            require(restored.tobytes() == initial.tobytes(), 'STATE_RESTORATION_DIFFERS')
            require(data.time == rows[0]['simulation_time_sec'], 'SOURCE_CLOCK_CHANGED')
            held = data.ctrl[actuators].copy()
            require(all(np.array_equal(held, row['measurement']['ctrl']) for row in rows), 'RECORDED_CONTROL_NOT_HELD')
            require(np.array_equal(data.qpos[qadr], rows[0]['measurement']['joint_qpos'])
                    and np.array_equal(data.qvel[vadr], rows[0]['measurement']['joint_qvel']), 'RECORDED_STATE_MEASUREMENT_DIFFERS')
            backend = engine.MujocoDigitalTwinBackend(ros_sync_joint_states=False); backend._mujoco = mj
            checks = ClosureWorldChecks(engine, np); checks.preclose = np.asarray(case['preclose_position_m'], dtype=float)
            original_mocap = (data.mocap_pos.copy(), data.mocap_quat.copy())
            case_result = dict(name=case['name'], source_steps=case['source_steps'], exact_matched_steps=0, samples=[])
            result['cases'].append(case_result)
            for expected in rows[1:]:
                require(time.monotonic() < deadline and result['total_physical_steps'] < 3, 'FINITE_BUDGET_EXHAUSTED')
                before_q, before_v = data.qpos.copy(), data.qvel.copy()
                backend._command_arm_joint_positions(model, data, joints, actuators, held)
                require(np.array_equal(before_q, data.qpos) and np.array_equal(before_v, data.qvel), 'CONTROLLER_REWROTE_DYNAMIC_STATE')
                require(np.array_equal(data.ctrl, expected['measurement']['ctrl']), 'CONTROL_WRITE_DIFFERS')
                require(np.isfinite(data.ctrl).all() and np.all(data.ctrl >= model.actuator_ctrlrange[:, 0])
                        and np.all(data.ctrl <= model.actuator_ctrlrange[:, 1]), 'CONTROL_LIMIT')
                before_time = float(data.time); tick = time.perf_counter_ns()
                mj.mj_step(model, data)
                cost = time.perf_counter_ns() - tick; result['total_physical_steps'] += 1
                warnings = backend._numerical_instability_events(data)
                require(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all(), 'NONFINITE_STATE')
                mj.mj_forward(model, data)
                pairs = []; details = []
                for index in range(data.ncon):
                    contact = data.contact[index]
                    first, second = int(model.geom_bodyid[contact.geom1]), int(model.geom_bodyid[contact.geom2])
                    force = np.empty(6); mj.mj_contactForce(model, data, index, force)
                    pairs.append(dict(body1=mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY, first) or 'world',
                        body2=mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY, second) or 'world',
                        geom1=int(contact.geom1), geom2=int(contact.geom2), distance_m=float(contact.dist),
                        position_m=contact.pos.tolist(), normal_contact_frame=contact.frame[:3].tolist(),
                        force_torque_contact_frame=force.tolist(), normal_force_n=float(force[0]),
                        target_support=({first, second} == {target, support}),
                        target_finger=target in (first, second) and any(finger in (first, second) for finger in (left, right))))
                    details.append(dict(index=index, dim=int(contact.dim), efc_address=int(contact.efc_address),
                        frame=contact.frame.tolist(), friction=contact.friction.tolist(),
                        solref=contact.solref.tolist(), solimp=contact.solimp.tolist()))
                velocity = np.empty(6); mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_BODY, target, velocity, 0)
                gap = float(aperture.measure(data)); q = data.qpos[qadr]; v = data.qvel[vadr]
                measurement = dict(joint_qpos=q.tolist(), joint_qvel=v.tolist(), ctrl=data.ctrl.tolist(),
                    actuator_force=data.actuator_force.tolist(), target_position_m=data.xpos[target].tolist(),
                    target_quaternion_wxyz=data.xquat[target].tolist(), target_height_m=float(data.xpos[target, 2]),
                    target_velocity_rot_lin=velocity.tolist(), aperture_m=gap, contact_pairs=pairs,
                    support_contact=any(pair['target_support'] and pair['normal_force_n'] > 0 for pair in pairs),
                    slip=None, numerical_warnings=warnings, commanded_velocity_rad_s=None)
                state = np.empty(140); mj.mj_getState(model, data, state, 8191)
                difference = exact(state.tolist(), expected['state'], 'state')
                if difference is None:
                    difference = exact(float(data.time), expected['simulation_time_sec'], 'simulation_time_sec')
                if difference is None:
                    difference = exact(measurement, {key: value for key, value in expected['measurement'].items()
                                       if key != 'closure_finger_tracking'}, 'measurement')
                finger_error = float(np.max(np.abs(q[6:] - held[6:])))
                tracking = dict(physical_step=expected['round_step'], simulation_time_sec=float(data.time),
                    phase=expected['phase'], error_m=finger_error, original_limit_m=.001,
                    strict_predicate_exceeded=finger_error > .001, measurement_only=True, applied_finger_stop=False)
                if difference is None:
                    difference = exact(tracking, expected['measurement']['closure_finger_tracking'], 'closure_finger_tracking')
                world_failure = checks.observe(measurement, -data.xmat[palm].reshape(3, 3)[:, 1].copy(), expected['phase'])
                try:
                    loaded_opposed_contact(checks.last); loaded = True; loaded_failure = None
                except (KeyError, TypeError, ValueError) as exc:
                    loaded = False; loaded_failure = str(exc)
                sample = dict(source_step=expected['round_step'], source_time_sec=float(data.time),
                    exact_difference=difference, integration_state=state.tolist(), measurement=measurement,
                    original_finger_tracking=tracking, original_contact=checks.last, world_failure=world_failure,
                    loaded_opposed_contact=loaded, loaded_failure=loaded_failure, contact_constraint_details=details,
                    solver_niter=np.asarray(data.solver_niter).tolist(), mj_step_wall_ns=cost)
                case_result['samples'].append(sample)
                require(difference is None, 'BASELINE_REPRODUCTION_MISMATCH: stop; no causal conclusion')
                require(not warnings and float(data.time) > before_time and cost <= 2_000_000_000, 'NUMERIC_CLOCK_OR_STEP_WATCHDOG')
                require(gap <= .05 + 1e-9, 'PHYSICAL_APERTURE_LIMIT')
                require(np.all(q >= model.jnt_range[joints, 0] - 1e-9)
                        and np.all(q <= model.jnt_range[joints, 1] + 1e-9), 'PHYSICAL_JOINT_LIMIT')
                require(np.all(data.actuator_force >= model.actuator_forcerange[:, 0] - 1e-9)
                        and np.all(data.actuator_force <= model.actuator_forcerange[:, 1] + 1e-9), 'ACTUATOR_FORCE_LIMIT')
                require(np.array_equal(data.mocap_pos, original_mocap[0]) and np.array_equal(data.mocap_quat, original_mocap[1])
                        and not np.any(data.xfrc_applied) and not np.any(data.qfrc_applied), 'FORBIDDEN_SUPPORT_OR_EXTERNAL_FORCE')
                limits = configuration['engineering_stability_criteria']
                require(np.max(np.abs(v[:6])) <= limits['max_arm_speed_rad_s'], 'ARM_SPEED_DIVERGENCE')
                require(np.max(np.abs(q[:6] - held[:6])) <= limits['max_arm_error_rad'], 'ARM_TRACKING_ERROR')
                require(abs(float(q[-2] + q[-1])) <= limits['max_mimic_residual_m'], 'FINGER_MIMIC_RESIDUAL')
                require(world_failure is None, 'ORIGINAL_WORLD_GUARD: ' + str(world_failure))
                after_observer = np.empty(140); mj.mj_getState(model, data, after_observer, 8191)
                require(after_observer.tobytes() == state.tobytes(), 'DIAGNOSTIC_CHANGED_INTEGRATION_STATE')
                case_result['exact_matched_steps'] += 1
            from simulation_validation.evidence import plain
            final_difference = exact(plain(checks.last), final_original, 'original_final_closure')
            case_result['final_contact_difference'] = final_difference
            require(final_difference is None, 'ORIGINAL_FINAL_CONTACT_DIFFERS')
            require(loaded is case['expected_final_loaded_contact'], 'ORIGINAL_CONTACT_OUTCOME_DIFFERS')
            case_result['original_final_contact_reproduced'] = True
        require(result['total_physical_steps'] == 3 and time.monotonic() < deadline, 'INCOMPLETE_OR_WALL_BUDGET')
        result['diagnostic_complete'] = True; result['baseline_reproduced'] = True
    except Exception as exc:
        result['failure'] = dict(type=type(exc).__name__, reason=str(exc))
    finally:
        result['wall_sec'] = time.monotonic() - began
        with (output / 'tail_replay_result.json').open('x') as stream:
            json.dump(result, stream, allow_nan=False, indent=2); stream.write('\n')
    print(json.dumps({key: result.get(key) for key in
        ('diagnostic_complete', 'baseline_reproduced', 'total_physical_steps', 'failure')}))
    return 0 if result['diagnostic_complete'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--criteria', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    raise SystemExit(execute(arguments.criteria, arguments.output))
