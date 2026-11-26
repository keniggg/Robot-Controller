"""Sealed selected-case metrics only; no services, physics or old-trajectory reread.

Use the unchanged R1204 analyzer's low-level evidence readers, avoiding its
analyze_run assumption that original_task_result must be a dict. Preserve
None and missing action evidence explicitly; never infer task success.
"""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.gpu_session_service import unit_info
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
parser=argparse.ArgumentParser(description='Sealed per-case descriptive metrics; no physics')
parser.add_argument('--case',choices=('A','B','C'),required=True)
args=parser.parse_args()
BATCH_REF=reference(C/'complete_batch_plan_r1330/criteria.json')
BATCH=json.loads(checked_path(BATCH_REF).read_bytes())
CASE=next(x for x in BATCH['cases'] if x['case_id']==args.case)
LINK_NUMBER,TASK_NUMBER,PERF_NUMBER={'A':(1332,1334,1337),'B':(1312,1314,1317),'C':(1320,1322,1325)}[args.case]
P=C/('link_r'+str(LINK_NUMBER))/'experiments'/('gpu_render_task_r'+str(TASK_NUMBER))/'physics'
assert CASE['link_root']==str(P.parents[2]) and CASE['task_name']==P.parent.name
assert CASE['task_unit']=='simulation-gpu-render-task-r'+str(TASK_NUMBER)+'.service'
assert BATCH['source_manifest']==reference(C/'source_manifest_r1281.json')
LABEL='R'+str(TASK_NUMBER)
OUT=C/('performance_r'+str(PERF_NUMBER))
HELPER = W/'.runtime/simulation_resume_r1017/performance_r1204.py'
HELPER_SHA = 'ed37534ea9f76b646dfe1539e620c47e41269408e75368f05681be60855ecc6c'


def require(condition, message):
    if not condition:
        raise ValueError(message)


def short_trajectory(analyzer, path, expected, epoch, run_id, steps):
    """Validate a sealed zero/one-step trace without fabricating a main span."""
    before = analyzer.identity(path); digest = hashlib.sha256()
    count = cumulative = 0; first = last = None
    with path.open('rb') as stream:
        for count, raw in enumerate(stream, 1):
            require(count <= 1 and raw.endswith(b'\n'), 'unexpected short/unsealed trajectory')
            digest.update(raw); row = json.loads(raw)
            require(row['run_id'] == run_id and row['hardware_connected'] is False,
                    'short trajectory run/hardware identity differs')
            require(type(row['real_mj_step_calls']) is int and row['real_mj_step_calls'] == count,
                    'short trajectory physical step sequence differs')
            require(type(row['producer_monotonic_ns']) is int
                    and math.isfinite(row['simulation_time_sec']), 'invalid short trajectory clock')
            require(type(row['mj_step_wall_ns']) is int and row['mj_step_wall_ns'] >= 0,
                    'invalid short trajectory physical work counter')
            cumulative += row['mj_step_wall_ns']
            first = last = analyzer.compact(row, epoch, cumulative, count, raw)
    require(analyzer.identity(path) == before, 'short trajectory changed during analysis')
    require(digest.hexdigest() == expected['sha256'], 'short trajectory differs from sealed SHA256')
    require(count == steps, 'short trajectory/actual step counts differ')
    total = dict(rows=count, first=first, last=last,
        recorded_sample_span_sim_sec=0. if count == 1 else None,
        recorded_sample_span_wall_sec=0. if count == 1 else None,
        recorded_step_work_sec=cumulative/1e9,
        main_span_unavailable='zero/one physical sample cannot establish a main-motion interval')
    ref = dict(path=str(path.resolve()), sha256=digest.hexdigest(), size_bytes=before[2])
    return total, None, ref, before


def analyze_current(analyzer):
    paths, data, refs, identities = analyzer.sealed_inputs(P)
    source_ref = reference(C/'source_manifest_r1281.json')
    require(data['isolation'].get('source_manifest_sha256') == source_ref['sha256'],
            'current case source differs from frozen1281 manifest')
    worker = data['worker_results']; marker = data['stepping_finished']
    steps = worker['total_physical_steps']; run_id = worker['run_id']
    require(type(steps) is int and steps >= 0 and marker['real_steps'] == steps,
            'invalid/mismatching original physical step count')
    epoch = data['task_clock']['binding']['source_epoch_ns']
    require(type(epoch) is int and epoch > 0, 'invalid original source epoch')
    events_path = P/'production_graph/virtual_execution/events.jsonl'
    action = terminal = events_ref = events_identity = None
    unavailable = 'original action event log unavailable; no main execution may be inferred'
    if events_path.is_file():
        action, terminal, events_ref, events_identity, unavailable = analyzer.action_events(events_path)
    expected = data['round_results']['raw_trajectory']; trajectory_path = Path(expected['path'])
    require(trajectory_path.resolve() == (P/'round_00/trajectory.jsonl').resolve(),
            'sealed trajectory path differs from selected run')
    if steps >= 2:
        total, segment, trajectory_ref, trajectory_identity = analyzer.stream_trajectory(
            trajectory_path, expected, epoch, run_id, action, terminal)
    else:
        total, segment, trajectory_ref, trajectory_identity = short_trajectory(
            analyzer, trajectory_path, expected, epoch, run_id, steps)
    require(total['rows'] == steps, 'trajectory rows differ from actual physical step count')
    if total['last'] is not None:
        require(total['last']['real_mj_step_calls'] == steps
                and total['last']['producer_monotonic_ns'] <= marker['finished_monotonic_ns'],
                'last original trajectory step/finish order differs')
    for key,path in paths.items():
        require(analyzer.identity(path) == identities[key], 'sealed evidence changed: '+str(path))
    if events_identity is not None:
        require(analyzer.identity(events_path) == events_identity, 'sealed action event log changed')
    require(analyzer.identity(trajectory_path) == trajectory_identity, 'sealed trajectory changed')
    require(reference(C/'source_manifest_r1281.json') == source_ref, 'frozen manifest changed')
    parent, child = data['rpc_parent'], data['rpc_child']
    parent_metrics = parent.get('synchronous_ipc_wall')
    if (isinstance(parent_metrics, dict) and isinstance(child.get('operation_costs'), dict)
            and all(isinstance(parent_metrics.get(op), dict)
                and type(parent_metrics[op].get('calls')) is int and parent_metrics[op]['calls'] > 0
                for op in analyzer.RPCS)):
        rpc = dict(analyzer.rpc_summary(parent, child), available=True)
    else:
        rpc = dict(available=False, reason='sealed record lacks positive complete three-operation counters',
            parent_response_wait_is_not_compute_time=True, counts_or_cpu_not_fabricated=True)
    task_result = worker.get('original_task_result')
    inputs = dict(refs, trajectory=trajectory_ref)
    if events_ref is not None: inputs['action_events'] = events_ref
    result = dict(label=LABEL, run_id=run_id, source_epoch_ns=epoch, inputs=inputs,
        original_outcome=dict(success=worker.get('success'), original_task_result=task_result,
            original_task_success=task_result.get('success') if isinstance(task_result, dict) else None,
            original_task_result_is_none=task_result is None, grasp_status=worker.get('grasp_status'),
            finalization_complete=worker.get('finalization_complete'),
            isolation_returncode=data['isolation']['returncode'],
            termination_excerpt=str(data['round_results'].get('termination', ''))[:240],
            complete_termination_in_bound_round_results=True),
        trajectory_samples=total, main_motion=segment,
        main_motion_unavailable=(unavailable or 'insufficient original samples or actual terminal feedback'
            if segment is None else None),
        whole_run=dict(physics_wall_sec=worker['physics_wall_sec'],
            outer_isolation_wall_sec=data['isolation']['wall_sec'],
            source_elapsed_sec=data['task_clock']['simulated_elapsed_sec'],
            task_clock_real_elapsed_sec=data['task_clock']['real_elapsed_sec'], physical_steps=steps,
            scope='descriptive actual run metrics; different task outcomes are not a speed-only contrast'),
        rpc=rpc)
    return result, source_ref


def main():
    helper_ref = reference(HELPER)
    require(helper_ref['sha256'] == HELPER_SHA, 'unchanged low-level analyzer source required')
    spec = importlib.util.spec_from_file_location('sealed_performance_more', HELPER)
    analyzer = importlib.util.module_from_spec(spec); spec.loader.exec_module(analyzer)
    prior_path = C/'performance_r1291/results.json'
    prior, prior_ref, prior_identity = analyzer.stable_json(prior_path)
    require(prior.get('analysis_helper') == helper_ref and prior.get('run', {}).get('label') == 'R1288',
            'saved accepted R1288 summary binding differs')
    task_state=unit_info(CASE['task_unit'])
    require(task_state.get('ActiveState') in ('inactive','failed') and task_state.get('MainPID')=='0',
        'selected task must be inactive before sealed metrics')
    analysis_error=None
    try:
        run, source_ref = analyze_current(analyzer)
    except (OSError,KeyError,TypeError,ValueError,AttributeError,json.JSONDecodeError) as exc:
        analysis_error=dict(type=type(exc).__name__,message=str(exc))
        source_ref=reference(C/'source_manifest_r1281.json')
        available_inputs={}
        worker={}
        for key,name in [('worker_results','worker_results.json'),('stepping_finished','stepping_finished.json'),('isolation','isolation_result.json')]:
            f=P/name
            if f.is_file():
                try:
                    value,binding,_=analyzer.stable_json(f);available_inputs[key]=binding
                    if key=='worker_results':worker=value
                except (OSError,ValueError,TypeError,json.JSONDecodeError):pass
        task_result=worker.get('original_task_result')
        run=dict(label=LABEL,run_id=worker.get('run_id'),inputs=available_inputs,
            original_outcome=dict(success=worker.get('success'),original_task_result=task_result,
                original_task_success=task_result.get('success') if isinstance(task_result,dict) else None,
                original_task_result_is_none=task_result is None,finalization_complete=worker.get('finalization_complete')),
            main_motion=None,main_motion_unavailable='sealed analysis incomplete; see explicit analysis_error',
            whole_run=dict(physics_wall_sec=worker.get('physics_wall_sec'),physical_steps=worker.get('total_physical_steps')),
            unavailable_metrics_not_fabricated=True)
    require(analyzer.identity(prior_path) == prior_identity, 'saved old summary changed')
    old, current = prior['run'].get('main_motion'), run.get('main_motion')
    comparable = bool(old is not None and current is not None
        and old.get('terminal_success') is True and current.get('terminal_success') is True)
    comparison = dict(available=comparable, reference_label='R1288', current_label=LABEL,
        reference_main_terminal_success=old.get('terminal_success') if old else None,
        current_main_terminal_success=current.get('terminal_success') if current else None,
        same_interval_definition=True, isolated_single_cause_claimed=False,
        scope='same fourth-action role; scene/planned path/run load can differ; no causal speed-only attribution',
        old_trajectory_reread=False)
    if comparable:
        require(old['wall_sec'] > 0 and current['wall_sec'] > 0, 'invalid successful main intervals')
        comparison.update(old_wall_sec=old['wall_sec'], current_wall_sec=current['wall_sec'],
            actual_main_wall_speedup=old['wall_sec']/current['wall_sec'],
            actual_main_wall_reduction_fraction=1.-current['wall_sec']/old['wall_sec'],
            old_sim_sec=old['sim_sec'], current_sim_sec=current['sim_sec'],
            old_planned_trajectory_sec=old['planned_trajectory_duration_sec'],
            current_planned_trajectory_sec=current['planned_trajectory_duration_sec'])
    else:
        comparison['unavailable_reason'] = 'both mains need original actual successful terminal evidence'
    result = dict(schema=1,kind='sealed_case_main_motion_performance',case_id=args.case,batch_plan=BATCH_REF,analysis_complete=analysis_error is None,analysis_error=analysis_error,task_state=task_state,run=run,
        source_manifest=source_ref,prior_analysis=prior_ref,main_comparison=comparison,
        helper=reference(__file__),analysis_helper=helper_ref,
        reused_analyze_run=False,none_task_result_preserved=True,hardware_connected=False,
        full_task_success=None,full_task_success_inferred=False,realtime_acceptance=False,
        whole_task_wall_speedup_attributed_to_speed=False,
        trace_memory='one current sealed trajectory pass; only old summary, never old trajectory')
    storage,binding = _storage(OUT,'ssd'); OUT.mkdir(); result['storage_binding'] = binding
    write_new(OUT/'results.json',result); storage.validate(OUT,expected=binding)
    summary = run.get('main_motion')
    print(json.dumps(dict(output=str(OUT/'results.json'),comparison=comparison,
        original_task_result_is_none=run['original_outcome']['original_task_result_is_none'],
        main_motion_unavailable=run['main_motion_unavailable'],
        analysis_complete=analysis_error is None,analysis_error=analysis_error,current_main=(dict(sim_sec=summary['sim_sec'],wall_sec=summary['wall_sec'],
            physical_steps=summary['steps'],terminal_success=summary['terminal_success']) if summary else None)),
        ensure_ascii=False,allow_nan=False))


if __name__ == '__main__':
    main()
