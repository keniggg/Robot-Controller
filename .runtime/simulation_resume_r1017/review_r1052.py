"""Review the independent R1050 (review R1052) supplemental-view through loaded-closure phase.

No physics is advanced and no missing original result is manufactured. Failed
and incomplete runs still receive a review. Only the exact owned data services
are closed, in finally, after the task itself is verified stopped.
"""
import argparse
import collections
import datetime
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.gpu_session_service import BROKER, DISPATCH, unit_info
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P = C/'link_r1048/experiments/gpu_render_task_r1050/physics'
G = P/'production_graph'
TASK = 'simulation-gpu-render-task-r1050.service'
DISPLAY = 'simulation-resident-display-r1017.service'
MANIFEST = C/'source_manifest_r1057.json'


def inactive(info):
    return info.get('ActiveState') in ('inactive', 'failed') and info.get('MainPID') == '0'


def identity(pid):
    proc = Path('/proc')/str(pid)
    raw = (proc/'cmdline').read_bytes()
    return (raw.decode().rstrip('\0').split('\0'),
        int((proc/'stat').read_text().rsplit(')', 1)[1].split()[19]),
        hashlib.sha256(raw).hexdigest())


def close_exact(unit, module, session):
    row = dict(unit=unit, attempted=False, before=unit_info(unit))
    try:
        before = row['before']
        if before.get('ActiveState') not in ('active', 'activating', 'deactivating'):
            row['after'] = unit_info(unit)
            return row
        if module not in before.get('ExecStart', '') or str(session) not in before.get('ExecStart', ''):
            raise ValueError('ExecStart does not identify this owned activation')
        pid = int(before.get('MainPID', '0'))
        if pid <= 0:
            raise ValueError('active unit lacks a verifiable owner PID')
        bound = identity(pid)
        argv = bound[0]; index = argv.index('-m')
        if (argv[index+1:index+3] != [module, 'run']
                or argv[argv.index('--session')+1] != str(session)):
            raise ValueError('live module/session argv differs')
        if unit_info(unit).get('MainPID') != str(pid) or identity(pid) != bound:
            raise ValueError('owner changed before stop')
        row.update(attempted=True, owner=dict(pid=pid, start_ticks=bound[1], argv_sha256=bound[2]))
        stopped = subprocess.run(['systemctl', '--user', 'stop', unit],
            capture_output=True, text=True, timeout=20)
        row.update(returncode=stopped.returncode, stdout=stopped.stdout, stderr=stopped.stderr)
        if stopped.returncode:
            row['error'] = 'owned service stop returned nonzero'
    except (OSError, ValueError, IndexError, subprocess.SubprocessError) as exc:
        row['error'] = type(exc).__name__+': '+str(exc)
    row['after'] = unit_info(unit)
    return row


def positive_int(value):
    return type(value) is int and value > 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=C/'runtime_review_r1052')
    args = parser.parse_args()
    out = args.output.absolute()
    if out.parent != C or out.resolve() != out:
        raise ValueError('new direct campaign child output required')
    task = unit_info(TASK)
    if not inactive(task):
        raise RuntimeError('task must be inactive with MainPID=0; no services stopped')
    storage, binding = _storage(out, 'ssd'); out.mkdir(); (out/'snapshots').mkdir()
    result = dict(schema=1, at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        task_output=str(P), task_unit=task,
        acceptance_scope='independent supplemental-view to actual world bilateral loaded closure; no lift',
        simulation_phase_success=False, full_task_passed=False,
        full_autonomous_grasp_success=None, original_production_success_claimed=False,
        hardware_acceptance=False, real_time_performance_accepted=False,
        root_cause_confirmed=False, missing=[], parse_errors=[], evidence={}, checks={},
        reasons=[], classification='incomplete_independent_phase_evidence', storage_binding=binding)
    documents = {}; raw_files = {}

    def read(relative, *, json_data=True, required=False):
        if relative in raw_files:
            return documents.get(relative) if json_data else raw_files[relative]
        path = P/relative
        if not path.is_file():
            result['missing'].append(dict(path=relative, required=required))
            return None
        try:
            raw = path.read_bytes(); raw_files[relative] = raw
            target = out/'snapshots'/relative.replace('/', '__')
            with target.open('xb') as stream: stream.write(raw)
            assert target.read_bytes() == raw
            result['evidence'][relative] = dict(original_path=str(path),
                original_sha256=hashlib.sha256(raw).hexdigest(), bytes=len(raw),
                snapshot=reference(target), original_modified=False)
            if json_data:
                documents[relative] = json.loads(raw)
                return documents[relative]
            return raw
        except (OSError, ValueError, UnicodeDecodeError) as exc:
            result['parse_errors'].append(dict(path=relative, required=required, error=repr(exc)))
            return None

    def check(name, okay, reason):
        result['checks'][name] = bool(okay)
        if not okay: result['reasons'].append(reason)

    display_before = unit_info(DISPLAY)
    try:
        worker = read('worker_results.json', required=True)
        iso = read('isolation_result.json', required=True)
        read('stdout.log', json_data=False)
        graph = read('production_graph/results.json', required=True)
        parent = read('production_graph_process/parent_results.json')
        child = read('production_graph_process/child_results.json')
        sensor_child = read('sensor_process/child_results.json', required=True)
        sensor_parent = read('sensor_process/parent_results.json', required=True)
        sensor_runtime = read('sensor_process/runtime.json', required=True)
        sensor_configuration = read('sensor_process/configuration.json', required=True)
        sensor_request = read('sensor_process/seal_request.json', required=True)
        sensor_progress = read('sensor_process/finalization_progress.json', required=True)
        marker = read('stepping_finished.json', required=True)
        read('production_graph/original_attempt/results.json')
        for file in sorted((P/'production_graph_process').glob('timeout_*.capture.json')):
            read(str(file.relative_to(P)))
        audits = []
        for file in sorted(P.glob('imports.*.json')):
            audits.append(read(str(file.relative_to(P)), required=True))
        manifest = reference(MANIFEST) if MANIFEST.is_file() else None
        result['source_manifest'] = manifest
        isolation_ok = bool(isinstance(iso, dict) and iso.get('passed') is True
            and iso.get('returncode') == 0 and not iso.get('source_changed')
            and not iso.get('import_violations') and not iso.get('boundary_attempts')
            and iso.get('sandbox') and iso.get('seccomp') and audits
            and iso.get('imported_source_audits') == len(audits)
            and all(isinstance(a, dict) and a.get('complete') is True and not a.get('violations') for a in audits)
            and manifest and iso.get('source_manifest_sha256') == manifest['sha256'])
        check('complete_isolation_passed', isolation_ok, 'complete source/import/kernel isolation proof missing or not passed')
        steps = worker.get('total_physical_steps') if isinstance(worker, dict) else None
        rounds = worker.get('rounds') if isinstance(worker, dict) else None
        round_zero = rounds[0] if isinstance(rounds, list) and rounds and isinstance(rounds[0], dict) else {}
        result.update(physical_steps=steps, simulation_time_sec=round_zero.get('metrics', {}).get('simulated_sec'),
            physics_wall_sec=worker.get('physics_wall_sec') if isinstance(worker, dict) else None,
            termination=round_zero.get('termination'),
            original_task_result=worker.get('original_task_result') if isinstance(worker, dict) else None,
            graph_failure=worker.get('production_graph_failure') if isinstance(worker, dict) else None,
            graph_parent_failure=parent.get('failure') if isinstance(parent, dict) else None,
            graph_child_failure=child.get('failure') if isinstance(child, dict) else None)
        result['first_failure_evidence'] = dict(physical_termination=result['termination'],
            graph_transport=result['graph_parent_failure'], graph_child=result['graph_child_failure'],
            note='preserve recorded boundaries; do not infer an unobserved root cause from timeout alone')
        check('actual_world_steps', positive_int(steps), 'positive actual world step count unavailable')

        worker_sealed = bool(isinstance(worker, dict)
            and worker.get('finalization_complete') is True
            and worker.get('finalization_exit_code') == 0
            and worker.get('finalization_failures') == [])
        check('world_worker_finalization_complete', worker_sealed,
            'world worker finalization is missing, incomplete, or contains a component cleanup failure')
        sensor_errors = []; expected_seal = None
        try:
            from simulation_validation.sensor_finalization import (binding as seal_binding,
                FIELDS, SealingWatchdog, completed_child_metrics)
            if (not isinstance(worker, dict) or not isinstance(marker, dict)
                    or not isinstance(sensor_runtime, dict) or not isinstance(sensor_configuration, dict)
                    or not isinstance(sensor_parent, dict) or not isinstance(sensor_request, dict)
                    or not isinstance(sensor_child, dict) or not isinstance(sensor_progress, dict)):
                raise ValueError('required owned sensor sealing records are incomplete')
            run_id = worker.get('run_id'); pid = sensor_runtime.get('pid')
            expected_seal = seal_binding(P, run_id, pid)
            if (marker.get('real_steps') != steps or sensor_progress.get('phase') != 'completed'
                    or sensor_configuration.get('manifest', {}).get('run_id') != run_id
                    or sensor_parent.get('post_step_sealing_contract') != expected_seal
                    or any(sensor_request.get(k) != expected_seal[k] for k in FIELDS)
                    or any(sensor_progress.get(k) != expected_seal[k] for k in FIELDS)
                    or sensor_parent.get('finalization_progress') != sensor_progress):
                raise ValueError('sensor/marker/run/PID/fixed-step/source binding differs')
            # Review original completion clocks. The review's much later real
            # wall time must not invalidate a sealed historical completion.
            SealingWatchdog(expected_seal).check(sensor_progress,
                sensor_progress.get('observed_monotonic_ns'), steps)
            frames = sensor_request.get('frames')
            if (type(frames) is not int or frames <= 0 or sensor_parent.get('frames') != frames
                    or sensor_parent.get('returncode') != 0 or 'failure' not in sensor_parent
                    or sensor_parent['failure'] is not None or 'failure' not in sensor_child
                    or 'shutdown_error' not in sensor_parent or sensor_parent['shutdown_error'] is not None
                    or type(sensor_parent.get('physical_steps')) is not int
                    or sensor_parent['physical_steps'] != 0):
                raise ValueError('owned sensor parent is not cleanly drained')
            final_metrics = completed_child_metrics(sensor_child, sensor_progress, frames)
            retained = worker.get('rgbd_final_metrics')
            if (not isinstance(retained, dict) or retained.get('sensor_process', {}).get('pid') != pid
                    or retained.get('sensor_process', {}).get('frames') != frames
                    or retained.get('sensor_process', {}).get('failure') is not None
                    or retained.get('remote_render') != final_metrics.get('remote_render')):
                raise ValueError('worker final sensor metrics do not bind the owned durable child')
        except (KeyError, TypeError, ValueError, AttributeError, OSError, RuntimeError) as exc:
            sensor_errors.append(type(exc).__name__+': '+str(exc))
        result.update(sensor_sealing_binding=expected_seal, sensor_sealing_errors=sensor_errors,
            sensor_no_progress_supervision='original parent and outer bounded watchdog; completed-work clocks retained, no review-time renewal')
        check('owned_sensor_durable_completion', not sensor_errors,
            'owned sensor durable completion unverified: '+'; '.join(sensor_errors))

        event_bytes = read('production_graph/virtual_execution/events.jsonl', json_data=False, required=True)
        events = []
        if event_bytes is not None:
            try: events = [json.loads(line) for line in event_bytes.splitlines() if line]
            except (ValueError, UnicodeDecodeError) as exc:
                result['parse_errors'].append(dict(path='virtual_execution/events.jsonl', required=True, error=repr(exc)))
        accepted = [x for x in events if x.get('event') == 'action_accepted']
        terminals = [x for x in events if x.get('event') == 'action_terminal']
        actions = []; action_errors = []
        counts = collections.Counter(x.get('goal_id') for x in accepted)
        for action in accepted:
            goal = action.get('goal_id'); matches = [t for t in terminals if t.get('goal_id') == goal]
            end = matches[0] if len(matches) == 1 else None
            okay = bool(isinstance(goal, str) and goal and counts[goal] == 1 and end
                and end.get('state') == 3 and end.get('error_code') == 0
                and positive_int(action.get('start_ns')) and positive_int(end.get('source_ns'))
                and end['source_ns'] >= action['start_ns']
                and positive_int(end.get('actual_mj_step_count'))
                and positive_int(end.get('actual_feedback_stamp_ns'))
                and end['actual_feedback_stamp_ns'] <= end['source_ns'])
            actions.append(dict(goal_id=goal, accepted=action, terminal=end, verified=okay))
            if not okay: action_errors.append(dict(goal_id=goal, terminal_count=len(matches)))
        barrier_configuration = read('production_graph/virtual_execution/configuration.json', required=True)
        barrier_summary = read('production_graph/virtual_execution/results.json', required=True)
        barrier_errors = []; barrier_intervals = []; active_barrier = None; last_suppressed = 0
        for event in events:
            kind = event.get('event')
            if kind not in ('reference_write_barrier_entered', 'reference_write_barrier_left'): continue
            try:
                if kind == 'reference_write_barrier_entered':
                    words = event.get('sdk_position_words')
                    if (active_barrier is not None or not positive_int(event.get('source_ns'))
                            or not positive_int(event.get('retained_write_stamp_ns'))
                            or not 0 <= event['source_ns']-event['retained_write_stamp_ns'] <= 500000000
                            or not isinstance(event.get('binding_id'), str) or not event['binding_id']
                            or event.get('phase') not in (1, 5)
                            or event.get('physical_command_unchanged') is not True
                            or event.get('source_cache_modified') is not False
                            or event.get('candidate_changes_production_scheduling') is not True
                            or not isinstance(words, list) or len(words) != 7
                            or any(type(word) is not int for word in words)
                            or any(not 0 <= word <= 4095 for word in words[:6])
                            or not 0 <= words[6] <= 1000):
                        raise ValueError('entry lacks a valid paired-gate, retained actual SDK word proof')
                    active_barrier = dict(entered=event, baseline_ctrl=None, checked_actual_steps=0)
                else:
                    count = event.get('optional_commits_suppressed')
                    if (active_barrier is None or not positive_int(event.get('source_ns'))
                            or event['source_ns'] < active_barrier['entered']['source_ns']
                            or event.get('retained_write_stamp_ns') != active_barrier['entered']['retained_write_stamp_ns']
                            or type(count) is not int or count < last_suppressed):
                        raise ValueError('exit lacks the same retained actual write or monotonic suppression count')
                    active_barrier.update(left=event, actual_hold_verified=False)
                    barrier_intervals.append(active_barrier); active_barrier = None; last_suppressed = count
            except (KeyError, TypeError, ValueError) as exc:
                barrier_errors.append(str(exc))
        if active_barrier is not None: barrier_errors.append('paired candidate gate remains entered without a retained exit')
        status = barrier_summary.get('status', {}) if isinstance(barrier_summary, dict) else {}
        if (not isinstance(barrier_configuration, dict)
                or barrier_configuration.get('reference_write_barrier_candidate') is not True
                or status.get('reference_write_barrier_candidate') is not True
                or not barrier_intervals or last_suppressed <= 0
                or status.get('optional_same_word_commits_suppressed') != last_suppressed):
            barrier_errors.append('candidate was not enabled and actually exercised with complete entry/exit accounting')
        result.update(reference_write_barrier_intervals=barrier_intervals,
            candidate_evidence_replaces_original_release_checks=False)
        result.update(actions=actions, action_errors=action_errors, actual_task_motion_started=bool(accepted))
        check('actual_actions_confirmed', bool(actions) and all(a['verified'] for a in actions),
            'accepted actions lack unique successful measured terminals or valid source-time order')

        chain = []
        for file in sorted((G/'closure_phase').glob('chain_*.json')):
            row = read(str(file.relative_to(P)), required=True)
            if isinstance(row, dict): chain.append(row)
        arrivals = [x for x in chain if x.get('event') == 'original_observation_endpoint_check' and x.get('passed') is True]
        views = []
        for view in chain:
            if (view.get('event') != 'reached_view_rgbd_resolved' or view.get('resolved') is not True
                    or not positive_int(view.get('source_frame_stamp_ns'))
                    or view.get('source_frame_stamp_ns') != view.get('reference_source_stamp_ns')): continue
            for arrival in arrivals:
                stamp = arrival.get('source_stamp_ns'); delivered = view.get('source_stamp_ns')
                if not positive_int(stamp) or not positive_int(delivered) or stamp > delivered: continue
                eligible = [a['terminal'] for a in actions if a['verified'] and a['terminal']['source_ns'] <= stamp]
                if not eligible: continue
                latest = max(t['source_ns'] for t in eligible)
                if latest < view['source_frame_stamp_ns'] <= delivered:
                    views.append(dict(arrival=arrival, view=view, latest_successful_endpoint_ns=latest)); break
        result.update(chain=chain, original_observation_endpoint_passed=bool(arrivals), fresh_views=views)
        check('actual_arrival_and_new_rgbd', bool(views), 'no reached RGB-D capture later than the relevant actual successful endpoint')

        endpoint = read('production_graph/closure_phase/endpoint_request.json', required=True)
        closed_wire = read('production_graph/closure_phase/closed_plan.bin', json_data=False, required=True)
        closed_wire_ref = dict(path=str(G/'closure_phase/closed_plan.bin'),
            sha256=hashlib.sha256(closed_wire).hexdigest()) if closed_wire is not None else None
        check('closed_plan_wire_integrity', bool(isinstance(endpoint, dict) and closed_wire_ref
            and endpoint.get('plan_wire') == closed_wire_ref),
            'closed plan serialized bytes missing or differ from the endpoint reference')
        audit_rows = []
        for relative in ('production_graph/planning_audit.json', 'production_graph/planning_audit.json.execution'):
            row = read(relative)
            if isinstance(row, dict): audit_rows.append((relative, row))
        matches = [(name, row) for name, row in audit_rows if isinstance(endpoint, dict)
            and row.get('plan_id') == endpoint.get('plan_id')]
        audit_name, audit = matches[0] if matches else (None, {})
        surface = audit.get('multiview_surface', {}); metadata = audit.get('observe_return', {})
        registration = surface.get('latest_registration', {}) if isinstance(surface, dict) else {}
        binding_errors = []
        try:
            if not isinstance(endpoint, dict) or not endpoint.get('plan_id') or not matches:
                raise ValueError('closed plan lacks matching retained planning audit')
            if (audit.get('execution_strategy') != 'observe_return'
                    or audit.get('observation_motion_performed') is not True
                    or metadata.get('phase') != 'observation_contact' or surface.get('active') is not True):
                raise ValueError('matching plan does not record supplemental contact replanning')
            if (not endpoint.get('target_track_id')
                    or endpoint['target_track_id'] != metadata.get('target_track_id')
                    or endpoint['target_track_id'] != surface.get('target_track_id')
                    or not positive_int(audit.get('target_epoch'))
                    or audit.get('target_epoch') != metadata.get('target_epoch')
                    or audit.get('target_epoch') != surface.get('target_epoch')):
                raise ValueError('closed plan, registered surface and observation target identity differ')
            reached = metadata['reached_view']; fused = metadata['fused_source_stamps_ns']
            if (not isinstance(fused, list) or len(fused) < 2 or any(not positive_int(ns) for ns in fused)
                    or fused != surface.get('source_stamps_ns')
                    or not positive_int(surface.get('phase_id')) or not positive_int(reached.get('phase_id'))
                    or surface.get('phase_id') != reached.get('registration_phase_id')
                    or metadata.get('initial_surface_stamp_ns') not in fused
                    or reached.get('source_stamp_ns') not in fused
                    or audit.get('snapshot_stamp_ns') not in fused
                    or registration.get('ok') is not True
                    or registration.get('source_stamp_ns') != audit.get('snapshot_stamp_ns')):
                raise ValueError('same-source multiview registration/replanning binding incomplete')
            if not any(v['arrival'].get('plan_id') == metadata.get('view_plan_id')
                    and v['view'].get('phase_id') == reached.get('phase_id')
                    and v['view'].get('source_frame_stamp_ns') == reached.get('source_stamp_ns') for v in views):
                raise ValueError('registered reached view lacks this observation plan actual arrival/new RGB-D pair')
            # Planning-phase deadlines are intentionally NOT tested against the
            # final closure time. The original planner already admitted them.
            if type(endpoint.get('fused_view_count')) is not int or endpoint['fused_view_count'] < 2:
                raise ValueError('closed plan lacks multiple measured views')
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            binding_errors.append(str(exc))
        result.update(closure_endpoint=endpoint, planning_audit_path=audit_name,
            registration=registration, chain_binding_errors=binding_errors)
        check('same_plan_registered_replanning_chain', not binding_errors,
            'same-plan/target/view binding incomplete: '+'; '.join(binding_errors))

        world = read('round_00/closure_measurement.json', required=True)
        world_errors = []
        try:
            if (not isinstance(world, dict) or world.get('kind') != 'independent_world_closure_measurement'
                    or world.get('closure_component_verified') is not True
                    or world.get('checked_steps') != steps or not positive_int(world.get('closing_steps'))
                    or result['termination'] != 'SIMULATION_CLOSURE_ENDPOINT_REQUESTED'):
                raise ValueError('actual owner checked-step/closing/contact boundary incomplete')
            if not isinstance(endpoint, dict): raise ValueError('closure endpoint absent')
            ep_evidence = result['evidence']['production_graph/closure_phase/endpoint_request.json']
            if world.get('endpoint_request') != dict(path=ep_evidence['original_path'], sha256=ep_evidence['original_sha256']):
                raise ValueError('world result is not bound to this exact endpoint request')
            from simulation_validation.closure_phase import loaded_opposed_contact
            loaded_opposed_contact(world['final_contact'])
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            world_errors.append(str(exc))
        result.update(world_closure=world, world_closure_errors=world_errors,
            prediction_results_used_as_world_evidence=False)
        check('actual_world_loaded_closure', not world_errors,
            'world bilateral loaded closure unverified: '+'; '.join(world_errors))

        phases = collections.Counter(); trace_rows = 0; trace_error = None
        trace = P/'round_00/trajectory.jsonl'
        previous_sim_sec = 0.; previous_ctrl = None; barrier_index = 0
        sensor_epoch = sensor_configuration.get('epoch_ns') if isinstance(sensor_configuration, dict) else None
        if trace.is_file():
            try:
                if not positive_int(sensor_epoch): raise ValueError('sensor source epoch unavailable for actual command hold audit')
                with trace.open('rb') as stream:
                    for line in stream:
                        if not line.strip(): continue
                        row = json.loads(line); trace_rows += 1
                        phases[str(row.get('phase', 'unknown'))] += 1
                        sim_sec = row.get('simulation_time_sec'); ctrl = row.get('measurement', {}).get('ctrl')
                        if (type(sim_sec) not in (int,float) or not math.isfinite(sim_sec)
                                or sim_sec <= previous_sim_sec or row.get('run_id') != (worker or {}).get('run_id')):
                            raise ValueError('actual trajectory time/run binding is invalid')
                        command_source = sensor_epoch+round(previous_sim_sec*1e9)
                        while (barrier_index < len(barrier_intervals)
                                and command_source >= barrier_intervals[barrier_index]['left']['source_ns']):
                            barrier_index += 1
                        if barrier_index < len(barrier_intervals):
                            interval = barrier_intervals[barrier_index]
                            if interval['entered']['source_ns'] <= command_source < interval['left']['source_ns']:
                                if (not isinstance(ctrl, list) or len(ctrl) != 8
                                        or any(type(v) not in (int,float) or not math.isfinite(v) for v in ctrl)):
                                    raise ValueError('candidate held command lacks all actual actuator controls')
                                if interval['baseline_ctrl'] is None:
                                    if previous_ctrl is None or previous_ctrl != ctrl:
                                        raise ValueError('candidate entry changed a real actuator command')
                                    interval['baseline_ctrl'] = list(ctrl)
                                if ctrl != interval['baseline_ctrl']:
                                    raise ValueError('an arm or gripper actuator command changed while paired candidate gate held')
                                interval['checked_actual_steps'] += 1
                        previous_sim_sec = sim_sec; previous_ctrl = ctrl
                result['trajectory'] = reference(trace)
            except (OSError, ValueError, UnicodeDecodeError) as exc: trace_error = repr(exc)
        else: trace_error = 'actual world trajectory absent'
        result.update(phase_counts=dict(phases), trajectory_rows=trace_rows, trajectory_error=trace_error)
        for interval in barrier_intervals:
            interval['actual_hold_verified'] = (interval['checked_actual_steps'] > 0 and trace_error is None
                and positive_int(sensor_epoch) and interval['left']['source_ns'] <= sensor_epoch+round(previous_sim_sec*1e9))
        if not barrier_intervals or not all(v['actual_hold_verified'] for v in barrier_intervals):
            barrier_errors.append('actual owner trajectory does not verify every entered/exited candidate hold')
        result['reference_write_barrier_errors'] = barrier_errors
        check('paired_reference_write_barrier_exercised', not barrier_errors,
            'isolated candidate execution evidence incomplete: '+'; '.join(barrier_errors))
        no_lift = bool(not trace_error and trace_rows == steps and not phases.get('LIFT_OBJECT')
            and not phases.get('unknown')
            and isinstance(world, dict) and world.get('lift_tested') is False and world.get('lift_success') is None
            and isinstance(endpoint, dict) and endpoint.get('lift_tested') is False and endpoint.get('lift_success') is None
            and endpoint.get('original_production_success') is False and endpoint.get('real_tactile_claim') is False
            and endpoint.get('original_task_terminal_state') == 'HOLDING'
            and endpoint.get('full_task_success') is None)
        result.update(lift_tested=False if no_lift else None, lift_success=None,
            closure_completed=not world_errors)
        check('no_lift_actual_owner_boundary', no_lift, 'no-lift owner/endpoint/trajectory evidence incomplete')
        graph_ok = bool(isinstance(graph, dict) and not graph.get('background_failures')
            and not result['graph_failure'] and not result['graph_parent_failure']
            and not result['graph_child_failure'])
        check('graph_completed_without_transport_failure', graph_ok, 'graph final result absent or an original graph/transport failure remains')
        required_missing = any(x['required'] for x in result['missing']) or any(x['required'] for x in result['parse_errors'])
        check('required_evidence_complete', not required_missing, 'one or more required original records are missing/incomplete')
        passed = bool(result['checks']) and all(result['checks'].values())
        result.update(simulation_phase_success=passed, full_task_passed=passed,
            classification='complete_supplemental_to_loaded_closure_phase_passed' if passed else
                'independent_phase_not_passed_or_incomplete',
            supplemental_motion_started=bool(accepted and arrivals))
    except Exception as exc:
        result['review_error'] = dict(type=type(exc).__name__, message=str(exc))
        result['classification'] = 'independent_phase_review_incomplete'
        result['simulation_phase_success'] = result['full_task_passed'] = False
    finally:
        task_at_cleanup = unit_info(TASK); result['task_at_cleanup'] = task_at_cleanup
        owned = [('simulation-render-data-r1049.service', 'simulation_validation.render_broker',
                  C/'render_task_r1049/session.json'),
                 (DISPATCH, 'simulation_validation.gpu_registration_dispatch', C/'link_r1048/session.json'),
                 (BROKER, 'simulation_validation.gpu_broker', C/'link_r1048/session.json')]
        cleanup = ([close_exact(unit, module, session) for unit, module, session in owned]
            if inactive(task_at_cleanup) else [dict(unit=unit, attempted=False,
                error='task is no longer inactive; owned data service left untouched', after=unit_info(unit))
                for unit, _, _ in owned])
        result['cleanup'] = cleanup
        result['cleanup_complete'] = all(not row.get('error') and inactive(row['after']) for row in cleanup)
        result.update(display_before=display_before, display_after=unit_info(DISPLAY),
            resident_display_untouched=True, load_unit_observation_only=unit_info('simulation-load-r1051.service'),
            missing_original_results_fabricated=False)
        write_new(out/'results.json', result)
        (out/'reviewer.py').write_bytes(Path(__file__).read_bytes())
        storage.validate(out, expected=binding)
    print(json.dumps(dict(output=str(out), classification=result['classification'],
        simulation_phase_success=result['simulation_phase_success'], physical_steps=result.get('physical_steps'),
        reasons=result['reasons'], cleanup_complete=result['cleanup_complete']), ensure_ascii=False))
    return 0 if result['cleanup_complete'] and not result.get('review_error') else 2


if __name__ == '__main__':
    raise SystemExit(main())
