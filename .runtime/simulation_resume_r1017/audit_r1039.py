"""Derived partial-stage evidence audit of R1035; never upgrades acceptance.

This script writes only a new verified SSD audit directory. It preserves the
historical review, absent original summaries, actual pregrasp-stage rejection
and later cleanup failure. It does not start/stop any service or run physics.
"""
import collections
import datetime
import hashlib
import json
import math
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import canonical, reference, write_new
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P = C/'link_r1033/experiments/gpu_render_task_r1035/physics'
G = P/'production_graph'
OUT = C/'task_evidence_r1039b'
EXPECTED_STEPS = 151855
EXPECTED_SIM_SECONDS = 303.71


def main():
    storage, binding = _storage(OUT, 'ssd')
    OUT.mkdir()
    inputs = {}; missing = []; errors = []; parsed = {}
    summary = dict(schema=1, at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        kind='derived_partial_actual_task_evidence_audit', original_task=str(P.parent),
        original_evidence_modified=False, original_missing_results_fabricated=False,
        simulation_phase_success=False, full_task_passed=False,
        full_autonomous_grasp_success=None, original_pregrasp_stage_success=False,
        hardware_acceptance=False, real_time_performance_accepted=False,
        root_cause_of_wire_mismatch_confirmed=False, storage_binding=binding)

    def load(path, *, required=False):
        path = Path(path)
        if not path.is_file():
            missing.append(dict(path=str(path), required=required))
            return None
        try:
            raw = path.read_bytes()
            inputs[str(path)] = dict(path=str(path), sha256=hashlib.sha256(raw).hexdigest(), bytes=len(raw))
            value = json.loads(raw); parsed[str(path)] = value
            return value
        except (OSError, ValueError, UnicodeDecodeError) as exc:
            errors.append(dict(path=str(path), error=repr(exc)))
            return None

    def verify_ref(ref):
        if not isinstance(ref, dict) or not {'path', 'sha256'} <= set(ref):
            raise ValueError('typed evidence reference is incomplete')
        path = Path(ref['path'])
        if not path.is_absolute() or path.resolve() != path or P not in path.parents:
            raise ValueError('typed receipt reference leaves this exact physics output')
        value = load(path, required=True)
        if value is None or inputs[str(path)]['sha256'] != ref['sha256']:
            raise ValueError('typed receipt input digest differs')
        return value

    historical = C/'runtime_review_r1035/results.json'
    historical_before = reference(historical) if historical.is_file() else None
    try:
        round_zero = load(P/'round_00/results.json', required=True) or {}
        finished = load(P/'stepping_finished.json', required=True) or {}
        world = load(P/'round_00/closure_measurement.json', required=True) or {}
        isolation = load(P/'isolation_result.json') or {}
        sensor_parent = load(P/'sensor_process/parent_results.json')
        load(P/'sensor_process/child_results.json')
        load(P/'worker_results.json')
        load(P/'production_graph/results.json')
        load(P/'production_graph_process/parent_results.json')
        load(P/'production_graph_process/child_results.json')
        if historical_before:
            load(historical)
        run_id = round_zero.get('run_id')
        metrics = round_zero.get('metrics', {})
        termination = round_zero.get('termination', '')
        payload = {}
        if isinstance(termination, str) and '{' in termination:
            try: payload = json.loads(termination[termination.index('{'):])
            except ValueError as exc: errors.append(dict(path='round_00/results.json:termination payload', error=repr(exc)))
        summary['recorded_physical_termination'] = dict(
            prefix=termination[:termination.index('{')].strip() if isinstance(termination, str) and '{' in termination else termination,
            payload_code=payload.get('code'), payload_reason=payload.get('reason'),
            plan_id=payload.get('plan_id'), source='round_00/results.json termination',
            stepping_finished_same_termination=finished.get('termination') == termination)

        trace = P/'round_00/trajectory.jsonl'
        trace_digest = hashlib.sha256(); count = 0; first = None; last = None
        phases = collections.Counter(); trace_errors = []; previous_step = 0
        if trace.is_file():
            before = trace.stat()
            with trace.open('rb') as stream:
                for raw in stream:
                    trace_digest.update(raw)
                    if not raw.strip(): continue
                    row = json.loads(raw); count += 1
                    step = row.get('real_mj_step_calls')
                    if step != previous_step + 1:
                        trace_errors.append(dict(row=count, expected=previous_step+1, actual=step))
                    previous_step = step if type(step) is int else previous_step
                    if row.get('run_id') != run_id:
                        trace_errors.append(dict(row=count, error='run_id mismatch'))
                    phases[str(row.get('phase', 'unknown'))] += 1
                    compact = {k:row.get(k) for k in ('real_mj_step_calls', 'simulation_time_sec', 'phase', 'run_id')}
                    if first is None: first = compact
                    last = compact
            after = trace.stat()
            if (before.st_dev, before.st_ino, before.st_size, before.st_mtime_ns) != (
                    after.st_dev, after.st_ino, after.st_size, after.st_mtime_ns):
                trace_errors.append(dict(error='trajectory changed during audit'))
            inputs[str(trace)] = dict(path=str(trace), sha256=trace_digest.hexdigest(), bytes=after.st_size)
        else:
            missing.append(dict(path=str(trace), required=True))
            trace_errors.append(dict(error='trajectory absent'))
        steps_verified = bool(metrics.get('physical_steps') == EXPECTED_STEPS
            and finished.get('real_steps') == EXPECTED_STEPS and count == EXPECTED_STEPS
            and previous_step == EXPECTED_STEPS and finished.get('run_id') == run_id
            and math.isclose(metrics.get('simulated_sec', float('inf')), EXPECTED_SIM_SECONDS, abs_tol=1e-6)
            and last and math.isclose(last.get('simulation_time_sec', float('inf')), EXPECTED_SIM_SECONDS, abs_tol=1e-6)
            and not trace_errors)
        summary['actual_physics'] = dict(verified=steps_verified, run_id=run_id,
            round_step_count=metrics.get('physical_steps'), stepping_finished_step_count=finished.get('real_steps'),
            trace_rows=count, trace_first=first, trace_last=last, simulation_time_sec=metrics.get('simulated_sec'),
            metrics=metrics, phases=dict(phases), trace_errors=trace_errors,
            qpos_written_after_reset=round_zero.get('qpos_written_after_reset'))

        event_path = G/'virtual_execution/events.jsonl'
        events = []
        if event_path.is_file():
            raw = event_path.read_bytes(); inputs[str(event_path)] = dict(reference(event_path), bytes=len(raw))
            events = [json.loads(line) for line in raw.splitlines() if line]
        else: missing.append(dict(path=str(event_path), required=True))
        accepted = [x for x in events if x.get('event') == 'action_accepted']
        terminals = [x for x in events if x.get('event') == 'action_terminal']
        profiles = [x for x in events if x.get('event') == 'source_speed_profile_bound']
        actions = []
        for action in accepted:
            goal = action.get('goal_id'); ends = [t for t in terminals if t.get('goal_id') == goal]
            profile_rows = [x for x in profiles if x.get('goal_id') == goal]
            end = ends[0] if len(ends) == 1 else None
            profile = profile_rows[0].get('profile', {}) if len(profile_rows) == 1 else {}
            verified = bool(sum(a.get('goal_id') == goal for a in accepted) == 1 and end
                and end.get('state') == 3 and end.get('error_code') == 0
                and type(end.get('actual_mj_step_count')) is int and end['actual_mj_step_count'] > 0
                and end.get('source_ns', 0) >= action.get('start_ns', float('inf')))
            actions.append(dict(accepted=action, terminal=end, profile=profile,
                measured_joint_endpoint_and_stopped_velocity_verified=verified))

        chain = []
        for path in sorted((G/'closure_phase').glob('chain_*.json')):
            row = load(path, required=True)
            if isinstance(row, dict): chain.append(row)
        audit = load(G/'planning_audit.json', required=True) or {}
        metadata = audit.get('observe_return', {}); surface = audit.get('multiview_surface', {})
        reached = metadata.get('reached_view', {}); registration = surface.get('latest_registration', {})
        arrivals = [x for x in chain if x.get('event') == 'original_observation_endpoint_check'
            and x.get('passed') is True and x.get('plan_id') == metadata.get('view_plan_id')]
        matched_views = []
        for view in chain:
            if (view.get('event') != 'reached_view_rgbd_resolved' or view.get('resolved') is not True
                    or view.get('phase_id') != reached.get('phase_id')
                    or view.get('source_frame_stamp_ns') != view.get('reference_source_stamp_ns')
                    or view.get('source_frame_stamp_ns') != reached.get('source_stamp_ns')): continue
            for arrival in arrivals:
                endpoints = [a['terminal'] for a in actions if a['measured_joint_endpoint_and_stopped_velocity_verified']
                    and a['terminal']['source_ns'] <= arrival['source_stamp_ns']]
                if not endpoints: continue
                latest = max(t['source_ns'] for t in endpoints)
                if latest < view['source_frame_stamp_ns'] <= view['source_stamp_ns'] and arrival['source_stamp_ns'] <= view['source_stamp_ns']:
                    matched_views.append(dict(arrival=arrival, view=view, last_actual_endpoint_ns=latest)); break
        supplemental = actions[:3]
        three_moves = bool(len(actions) == 4 and len(supplemental) == 3
            and all(a['measured_joint_endpoint_and_stopped_velocity_verified'] for a in supplemental)
            and supplemental[-1]['profile'].get('original_planner') == 'observation')
        fused = metadata.get('fused_source_stamps_ns')
        registration_ok = bool(matched_views and audit.get('plan_id') == payload.get('plan_id')
            and audit.get('planning_origin') == 'observation_view_contact_preview'
            and audit.get('execution_strategy') == 'observe_return'
            and audit.get('observation_motion_performed') is True
            and metadata.get('phase') == 'observation_contact'
            and metadata.get('target_track_id') == surface.get('target_track_id')
            and audit.get('target_epoch') == metadata.get('target_epoch') == surface.get('target_epoch')
            and surface.get('active') is True and surface.get('phase_id') == reached.get('registration_phase_id')
            and isinstance(fused, list) and len(fused) >= 2 and fused == surface.get('source_stamps_ns')
            and reached.get('source_stamp_ns') in fused and audit.get('snapshot_stamp_ns') in fused
            and registration.get('ok') is True and registration.get('source_stamp_ns') == audit.get('snapshot_stamp_ns'))
        summary['supplemental_and_replan'] = dict(three_actual_moves_verified=three_moves,
            actions=actions, fresh_reached_view_pairs=matched_views, registration_and_replanning_verified=registration_ok,
            plan_id=audit.get('plan_id'), target_track_id=metadata.get('target_track_id'),
            target_epoch=audit.get('target_epoch'), fused_source_stamps_ns=fused,
            registration={k:registration.get(k) for k in ('ok', 'code', 'source_stamp_ns', 'rmse_m', 'rotation_deg')})

        predictions = []
        required_stages = ['original_sampled_reference_collision_check', 'opening', 'pregrasp', 'approach', 'grasp', 'loaded_opposed_closure']
        for path in sorted((G/'twin_boundary').glob('receipt_*.json')):
            receipt = load(path, required=True)
            item = dict(receipt=str(path), verified=False)
            try:
                response = verify_ref(receipt['response']); request = verify_ref(receipt['payload'])
                report = verify_ref(response['report'])
                prepared_request = verify_ref(report['request'])
                physics = response.get('physics', {})
                item.update(reported_kind=response.get('kind'), plan_id=response.get('plan_id'),
                    phase_ok=response.get('phase_ok'), failure_code=response.get('failure_code'),
                    prediction_mj_step_calls=physics.get('prediction_mj_step_calls'),
                    prediction_simulation_time_sec=physics.get('simulation_time_sec'),
                    stages_completed=physics.get('stages_completed'),
                    application_elapsed_source_sec=receipt.get('application_elapsed_source_sec'),
                    boundary_wall_sec=receipt.get('total_boundary_wall_sec'))
                item['request_binding'] = dict(
                    raw_transport_payload=receipt['payload'],
                    prepared_prediction_request=report['request'],
                    canonical_payload_equal=canonical(request) == canonical(prepared_request),
                    serialization_bytes_equal=receipt['payload']['sha256'] == report['request']['sha256'],
                    note='transport and prepared files retain their own original bytes and SHA256; normalized JSON objects must be exactly equal')
                item['verified'] = bool(response.get('kind') == 'simulation_loaded_closure_prediction_v1'
                    and response.get('evaluation_scope') == 'through_loaded_closure'
                    and response.get('plan_id') == audit.get('plan_id') == request.get('plan_id')
                    and report.get('request', {}).get('sha256') == response.get('request_sha256')
                    and canonical(request) == canonical(prepared_request)
                    and report.get('response') == {k:v for k,v in response.items() if k != 'report'}
                    and response.get('phase_ok') is True and response.get('failure_code') == ''
                    and response.get('hardware_connected') is False and response.get('lift_tested') is False
                    and response.get('lift_success') is None and response.get('full_task_success') is None
                    and physics.get('qpos_written_during_dynamic_steps') is False
                    and physics.get('stages_completed') == required_stages
                    and physics.get('prediction_mj_step_calls') == receipt.get('prediction_mj_step_calls')
                    and type(physics.get('prediction_mj_step_calls')) is int and physics['prediction_mj_step_calls'] > 0
                    and receipt.get('physical_simulation_performed') is True
                    and receipt.get('response_within_client_deadline') is True
                    and receipt.get('response_within_resource_watchdog') is True)
            except (KeyError, TypeError, ValueError, AttributeError) as exc:
                item['error'] = repr(exc)
            predictions.append(item)
        prediction_ok = bool(predictions and all(p['verified'] for p in predictions))
        summary['prediction_components'] = dict(typed_receipts=predictions, verified=prediction_ok,
            actual_world_closure_inferred_from_prediction=False)

        episode = payload.get('physical_reference_episode', {})
        transactions = episode.get('transaction_receipts', []) if isinstance(episode, dict) else []
        rejected = [(i, row) for i, row in enumerate(transactions) if row.get('success') is False]
        first_index, first_rejection = rejected[0] if rejected else (None, {})
        pregrasp = actions[3] if len(actions) == 4 else {}
        failure_state = first_rejection.get('state', {})
        pregrasp_ok = bool(pregrasp.get('measured_joint_endpoint_and_stopped_velocity_verified')
            and pregrasp.get('profile', {}).get('kind') == 'original_mapped_dual_reference_proof'
            and pregrasp.get('profile', {}).get('original_planner') == 'main'
            and pregrasp['accepted'].get('goal_id') == failure_state.get('action_goal_id')
            and pregrasp['profile'].get('mapped', {}).get('binding_id') == failure_state.get('binding_id'))
        release_rejected = bool(first_rejection.get('code') == 'REFERENCE_RELEASE_NOT_SAME_WIRE'
            and first_rejection.get('endpoint') == 'driver' and first_rejection.get('operation') == 6
            and payload.get('code') == 'CONTACT_PREGRASP_REJECTED'
            and payload.get('reason') == 'PHYSICAL_TYPED_REJECTED: REFERENCE_RELEASE_NOT_SAME_WIRE')
        summary['pregrasp_and_first_rejection'] = dict(
            actual_pregrasp_action_measured_joint_endpoint_verified=pregrasp_ok,
            original_pregrasp_stage_success=False,
            distinction='actual action joint endpoint/stopped check passed; the enclosing original pregrasp stage subsequently rejected release',
            first_failed_transaction_index=first_index,
            original_payload_json_pointer='/physical_reference_episode/transaction_receipts/'+str(first_index) if first_index is not None else None,
            first_failed_transaction=first_rejection,
            first_rejection_verified=release_rejected,
            underlying_wire_mismatch_reason_not_yet_determined=True)
        no_descent_or_close = bool(not phases.get('APPROACH_TARGET') and not phases.get('COMPLIANT_CLOSE')
            and world.get('closing_steps') == 0 and world.get('closure_component_verified') is False
            and world.get('endpoint_request') is None and not (G/'closure_phase/endpoint_request.json').exists())
        no_lift = bool(not phases.get('LIFT_OBJECT') and world.get('lift_tested') is False
            and world.get('lift_success') is None and round_zero.get('lift_success') is None)
        summary['unexecuted'] = dict(descent_and_closure_not_executed_verified=no_descent_or_close,
            world_closing_steps=world.get('closing_steps'), world_closure_component_verified=world.get('closure_component_verified'),
            world_closure_failure=world.get('failure'), no_lift_verified=no_lift,
            lift_tested=False if no_lift else None, lift_success=None)
        summary['separate_cleanup_failure'] = dict(worker_results_missing=not (P/'worker_results.json').is_file(),
            sensor_parent=sensor_parent, graph_parent_results_missing=not (P/'production_graph_process/parent_results.json').is_file(),
            sensor_child_results_missing=not (P/'sensor_process/child_results.json').is_file(),
            interpretation='physical-owner round result and stepping-finished marker precede record-sealing/child-close outcome; cleanup failure does not erase the sealed physical termination')
        summary['isolation_reported'] = {k:isolation.get(k) for k in ('passed', 'returncode', 'source_changed', 'import_violations', 'boundary_attempts')}
        summary['partial_actual_task_evidence_verified'] = bool(steps_verified and three_moves
            and registration_ok and prediction_ok and pregrasp_ok and release_rejected and no_descent_or_close and no_lift)
        summary['classification'] = 'partial_actual_task_evidence_with_original_pregrasp_release_rejection_and_secondary_cleanup_failure'
    except Exception as exc:
        summary['audit_error'] = dict(type=type(exc).__name__, message=str(exc))
        summary['partial_actual_task_evidence_verified'] = False
        summary['classification'] = 'partial_task_derived_audit_incomplete'
    finally:
        if historical_before:
            historical_after = reference(historical)
            summary['historical_review_unchanged'] = historical_before == historical_after
            summary['historical_review_reference'] = historical_before
            old_review = parsed.get(str(historical), {})
            summary['historical_review_physical_steps_preserved'] = old_review.get('physical_steps') if isinstance(old_review, dict) else None
            if not summary['historical_review_unchanged']:
                summary['partial_actual_task_evidence_verified'] = False
                errors.append(dict(path=str(historical), error='historical review changed during read-only audit'))
        summary.update(input_references=inputs, missing=missing, errors=errors,
            simulation_phase_success=False, full_task_passed=False,
            full_autonomous_grasp_success=None, original_pregrasp_stage_success=False)
        write_new(OUT/'results.json', summary)
        (OUT/'auditor.py').write_bytes(Path(__file__).read_bytes())
        storage.validate(OUT, expected=binding)
    print(json.dumps(dict(output=str(OUT), partial_actual_task_evidence_verified=summary['partial_actual_task_evidence_verified'],
        simulation_phase_success=False, physical_steps=summary.get('actual_physics', {}).get('round_step_count'),
        missing_original_worker_results=not (P/'worker_results.json').is_file()), ensure_ascii=False))
    return 0 if summary['partial_actual_task_evidence_verified'] and not errors else 2


if __name__ == '__main__':
    raise SystemExit(main())
