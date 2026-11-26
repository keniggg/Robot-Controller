"""Sealed R1201/R1156 main-motion performance; stdout by default, no services.

Do not run before both isolation_result.json records exist. Trajectories are
streamed once for SHA256 and sample statistics; no trajectory table is loaded.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
RUNS = {
    'R1156': C/'link_r1154/experiments/gpu_render_task_r1156/physics',
    'R1201': C/'link_r1199/experiments/gpu_render_task_r1201/physics',
}
RPCS = ('next_command', 'commit_written', 'update')


def require(value, reason):
    if not value:
        raise ValueError(reason)


def identity(path):
    stat = path.stat()
    return (stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)


def stable_json(path):
    before = identity(path)
    raw = path.read_bytes()
    value = json.loads(raw)
    require(identity(path) == before, 'record changed while reading: '+str(path))
    return value, dict(path=str(path.resolve()), sha256=hashlib.sha256(raw).hexdigest()), before


def sealed_inputs(directory):
    # isolation_result is written by the outer owner only after process wait.
    # Failed finalization can still be sealed; do not rewrite it as success.
    paths = {
        'isolation': directory/'isolation_result.json',
        'stepping_finished': directory/'stepping_finished.json',
        'worker_results': directory/'worker_results.json',
        'round_results': directory/'round_00/results.json',
        'task_clock': directory/'production_graph/task_clock/results.json',
        'rpc_parent': directory/'production_graph_process/parent_results.json',
        'rpc_child': directory/'production_graph_process/child_results.json',
    }
    require(all(p.is_file() for p in paths.values()),
            'run is not sealed; missing final records in '+str(directory))
    values, refs, identities = {}, {}, {}
    for key, path in paths.items():
        values[key], refs[key], identities[key] = stable_json(path)
    require(type(values['isolation']['returncode']) is int,
            'outer process return code is not final')
    require(values['stepping_finished']['kind'] == 'mujoco_physical_stepping_finished',
            'physical stepping completion marker unavailable')
    require(values['worker_results']['run_id'] == values['round_results']['run_id'] ==
            values['stepping_finished']['run_id'], 'sealed run identities differ')
    require(type(values['round_results']['ended_utc_ns']) is int,
            'round end was not recorded')
    return paths, values, refs, identities


def action_events(path):
    before = identity(path)
    sha = hashlib.sha256()
    accepted, terminals = [], []
    with path.open('rb') as stream:
        for raw in stream:
            sha.update(raw)
            row = json.loads(raw)
            if row.get('event') == 'action_accepted':
                accepted.append(row)
            elif row.get('event') == 'action_terminal':
                terminals.append(row)
    require(identity(path) == before, 'action event log changed during analysis')
    ref = dict(path=str(path.resolve()), sha256=sha.hexdigest())
    if len(accepted) < 4:
        return None, None, ref, before, 'fourth action was not accepted'
    action = accepted[3]
    matched = [r for r in terminals if r['goal_id'] == action['goal_id']]
    require(len(matched) <= 1, 'ambiguous fourth action terminal')
    if not matched:
        return action, None, ref, before, 'fourth action has no terminal feedback'
    return action, matched[0], ref, before, None


def compact(row, epoch, cumulative_step_ns, number, raw):
    return dict(line=number, line_sha256=hashlib.sha256(raw).hexdigest(),
        source_ns=epoch+round(row['simulation_time_sec']*1e9),
        simulation_time_sec=row['simulation_time_sec'],
        producer_monotonic_ns=row['producer_monotonic_ns'],
        real_mj_step_calls=row['real_mj_step_calls'], round_step=row['round_step'],
        cumulative_mj_step_wall_ns=cumulative_step_ns)


def stream_trajectory(path, expected, epoch, run_id, action, terminal):
    before = identity(path)
    sha = hashlib.sha256()
    first = last = prior = start = pre_start = end = None
    cumulative_step_ns = count = 0
    start_ns = action['start_ns'] if action else None
    feedback_ns = terminal.get('actual_feedback_stamp_ns') if terminal else None
    feedback_step = terminal.get('independent_velocity_real_step') if terminal else None
    require(feedback_ns is None or type(feedback_ns) is int, 'invalid terminal feedback time')
    require(feedback_step is None or type(feedback_step) is int, 'invalid terminal feedback step')
    with path.open('rb') as stream:
        for count, raw in enumerate(stream, 1):
            require(raw.endswith(b'\n'), 'unsealed partial trajectory row')
            sha.update(raw)
            row = json.loads(raw)
            require(row['run_id'] == run_id and row['hardware_connected'] is False,
                    'trajectory run/hardware identity differs')
            require(type(row['producer_monotonic_ns']) is int and
                    math.isfinite(row['simulation_time_sec']), 'invalid trajectory clock')
            cumulative_step_ns += row['mj_step_wall_ns']
            sample = compact(row, epoch, cumulative_step_ns, count, raw)
            if prior is not None:
                require(sample['producer_monotonic_ns'] > prior['producer_monotonic_ns'] and
                        sample['real_mj_step_calls'] == prior['real_mj_step_calls']+1 and
                        sample['source_ns'] > prior['source_ns'],
                        'trajectory order/physical steps differ')
            if first is None:
                first = sample
            if start_ns is not None and start is None and sample['source_ns'] >= start_ns:
                start, pre_start = sample, prior
            if feedback_step is not None and sample['real_mj_step_calls'] == feedback_step:
                end = sample
            elif feedback_step is None and feedback_ns is not None and sample['source_ns'] <= feedback_ns:
                end = sample
            prior = last = sample
    require(identity(path) == before, 'trajectory changed during streaming analysis')
    require(sha.hexdigest() == expected['sha256'], 'trajectory differs from sealed round SHA256')
    require(count > 1, 'trajectory is empty or insufficient')
    ref = dict(path=str(path.resolve()), sha256=sha.hexdigest(), size_bytes=before[2])
    total = dict(rows=count, first=first, last=last,
        recorded_sample_span_sim_sec=(last['source_ns']-first['source_ns'])/1e9,
        recorded_sample_span_wall_sec=(last['producer_monotonic_ns']-first['producer_monotonic_ns'])/1e9,
        recorded_step_work_sec=cumulative_step_ns/1e9)
    segment = None
    if action is not None and terminal is not None and feedback_ns is not None:
        require(start is not None and end is not None and pre_start is not None,
                'main action boundaries not covered by sealed trajectory')
        require(abs(end['source_ns']-feedback_ns) <= 2,
                'actual feedback step does not match the source timestamp within 2ns rounding')
        require(pre_start['source_ns'] < start_ns <= start['source_ns'] and
                0 <= start['source_ns']-start_ns <= 2_000_001,
                'main action start is not bracketed by original 2ms physics samples')
        sim = (end['source_ns']-start['source_ns'])/1e9
        wall = (end['producer_monotonic_ns']-start['producer_monotonic_ns'])/1e9
        require(sim > 0 and wall > 0, 'main interval is not positive')
        segment = dict(
            scope='first post-step capture at/after scheduled start through terminal actual-feedback step',
            sampling='no interpolation; start bracket retained, at most one original 2ms sample offset',
            action_goal_id=action['goal_id'], action_accepted=action, action_terminal=terminal,
            terminal_success=terminal.get('state') == 3 and terminal.get('error_code') == 0,
            planned_trajectory_duration_sec=action['duration_sec'],
            scheduled_start_to_feedback_source_sec=(feedback_ns-start_ns)/1e9,
            scheduled_start_to_terminal_notice_source_sec=(terminal['source_ns']-start_ns)/1e9,
            start_offset_ns=start['source_ns']-start_ns,
            feedback_offset_ns=end['source_ns']-feedback_ns,
            start_before=pre_start, start_capture=start, feedback_capture=end,
            sim_sec=sim, wall_sec=wall, rtf=sim/wall,
            steps=end['real_mj_step_calls']-start['real_mj_step_calls'],
            interval_convention='physical step and producer interval differences, not inclusive row count',
            mj_step_work_sec=(end['cumulative_mj_step_wall_ns']-
                              start['cumulative_mj_step_wall_ns'])/1e9)
    return total, segment, ref, before


def rpc_summary(parent, child):
    rows = {}
    costs = child['operation_costs']
    for operation in RPCS:
        p = parent['synchronous_ipc_wall'].get(operation)
        require(isinstance(p, dict) and p['calls'] > 0, 'missing RPC parent metrics: '+operation)
        phases = {}
        for phase in ('active_action', 'other'):
            parts = {}
            for label, key in (('operation', operation+'/'+phase),
                               ('response', operation+':response/'+phase)):
                value = costs.get(key)
                if value is not None:
                    parts[label] = dict(calls=value['calls'], wall_sec=value['wall_ns']/1e9,
                        thread_cpu_sec=value['thread_cpu_ns']/1e9,
                        max_wall_sec=value['max_wall_ns']/1e9, over_2ms=value['over_2ms'])
            phases[phase] = parts
        operation_parts = [v['operation'] for v in phases.values() if 'operation' in v]
        response_parts = [v['response'] for v in phases.values() if 'response' in v]
        rows[operation] = dict(parent_calls=p['calls'], parent_wall_sec=p['total_ns']/1e9,
            parent_mean_ms=p['total_ns']/p['calls']/1e6, parent_max_ms=p['max_ns']/1e6,
            parent_send_sec=p.get('send_ns', 0)/1e9,
            parent_response_wait_read_sec=p.get('response_wait_read_ns', 0)/1e9,
            parent_response_validation_sec=p.get('response_validation_ns', 0)/1e9,
            child_operation_calls=sum(v['calls'] for v in operation_parts),
            child_operation_wall_sec=sum(v['wall_sec'] for v in operation_parts),
            child_operation_thread_cpu_sec=sum(v['thread_cpu_sec'] for v in operation_parts),
            child_response_thread_cpu_sec=sum(v['thread_cpu_sec'] for v in response_parts),
            phases=phases)
    return dict(scope='whole-run cumulative counters; not main-motion-window counters',
        parent_wall_clock=parent.get('ipc_metrics_clock'),
        child_cpu_scope='RPC servicing thread_time_ns only; excludes other child threads',
        child_process_cpu_sec_all_threads=child['process_cpu_sec'],
        child_process_wall_sec=child['wall_sec'],
        parent_wait_is_not_compute_time=True, parent_child_times_not_additive=True,
        active_action_bucket_includes_all_actions=True, operations=rows)


def analyze_run(label, directory, sealed):
    paths, data, refs, identities = sealed
    epoch = data['task_clock']['binding']['source_epoch_ns']
    require(type(epoch) is int and epoch > 0, 'invalid source epoch')
    events_path = directory/'production_graph/virtual_execution/events.jsonl'
    action, terminal, events_ref, events_identity, unavailable = action_events(events_path)
    expected = data['round_results']['raw_trajectory']
    trajectory_path = Path(expected['path'])
    require(trajectory_path.resolve() == (directory/'round_00/trajectory.jsonl').resolve(),
            'sealed trajectory path differs from selected run')
    total, segment, trajectory_ref, trajectory_identity = stream_trajectory(
        trajectory_path, expected, epoch, data['worker_results']['run_id'], action, terminal)
    require(total['last']['real_mj_step_calls'] == data['stepping_finished']['real_steps'] ==
            data['worker_results']['total_physical_steps'], 'sealed physical step counts differ')
    require(total['last']['producer_monotonic_ns'] <=
            data['stepping_finished']['finished_monotonic_ns'], 'capture after stepping completion marker')
    for key, path in paths.items():
        require(identity(path) == identities[key], 'sealed input changed: '+str(path))
    require(identity(events_path) == events_identity and
            identity(trajectory_path) == trajectory_identity, 'run input changed at final check')
    worker = data['worker_results']
    return dict(label=label, run_id=worker['run_id'], source_epoch_ns=epoch,
        inputs=dict(refs, action_events=events_ref, trajectory=trajectory_ref),
        original_outcome=dict(success=worker.get('success'),
            original_task_success=worker.get('original_task_result', {}).get('success'),
            grasp_status=worker.get('grasp_status'),
            finalization_complete=worker.get('finalization_complete'),
            isolation_returncode=data['isolation']['returncode'],
            termination_excerpt=str(data['round_results'].get('termination', ''))[:240],
            complete_termination_in_bound_round_results=True),
        trajectory_samples=total, main_motion=segment,
        main_motion_unavailable=(unavailable or 'terminal lacks actual feedback timestamp'
                                 if segment is None else None),
        whole_run=dict(physics_wall_sec=worker['physics_wall_sec'],
            outer_isolation_wall_sec=data['isolation']['wall_sec'],
            source_elapsed_sec=data['task_clock']['simulated_elapsed_sec'],
            task_clock_real_elapsed_sec=data['task_clock']['real_elapsed_sec'],
            physical_steps=worker['total_physical_steps'],
            scope='different stage coverage/outcomes; descriptive only, not a speed-only causal contrast'),
        rpc=rpc_summary(data['rpc_parent'], data['rpc_child']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
        help='optional new verified SSD directory; only campaign/performance_r1204 is accepted')
    args = parser.parse_args()
    # Preflight both runs before opening/hashing either trajectory.
    sealed = {name: sealed_inputs(path) for name, path in RUNS.items()}
    runs = {name: analyze_run(name, path, sealed[name]) for name, path in RUNS.items()}
    old, new = runs['R1156']['main_motion'], runs['R1201']['main_motion']
    comparison = dict(available=old is not None and new is not None,
        isolates_speed_as_only_cause=False,
        reason='same main-stage role; different run clocks, other revisions, feedback mappings and task outcomes')
    if old is not None and new is not None:
        comparison.update(
            planned_trajectory_speed_ratio=old['planned_trajectory_duration_sec']/new['planned_trajectory_duration_sec'],
            measured_main_sim_ratio=old['sim_sec']/new['sim_sec'],
            measured_main_wall_speedup=old['wall_sec']/new['wall_sec'],
            measured_main_wall_reduction_fraction=1.-new['wall_sec']/old['wall_sec'],
            rtf_ratio=new['rtf']/old['rtf'],
            both_main_actions_succeeded=old['terminal_success'] and new['terminal_success'])
    result = dict(schema=1, kind='sealed_main_motion_and_whole_run_performance',
        summarizer=dict(path=str(Path(__file__).resolve()),
            sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
        runs=runs, main_comparison=comparison, hardware_connected=False,
        realtime_acceptance_claimed=False, new_task_success_inferred=False,
        whole_task_wall_speedup_attributed_to_speed=False,
        trace_memory='streaming O(1) trajectory samples; one SHA256 pass per closed trajectory')
    if args.output is not None:
        require(args.output.absolute() == C/'performance_r1204', 'only explicit new campaign output is allowed')
        sys.path.insert(0, str(W))
        from simulation_validation.isolation import _storage
        from simulation_validation.evidence import reference, write_new
        storage, binding = _storage(args.output, 'ssd')
        args.output.mkdir()
        result.update(storage_binding=binding, summarizer=reference(__file__))
        write_new(args.output/'results.json', result)
        storage.validate(args.output, expected=binding)
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

