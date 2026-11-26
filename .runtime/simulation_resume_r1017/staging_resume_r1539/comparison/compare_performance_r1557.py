"""One post-review, read-only comparison; writes only new performance1557 output.

No trajectory scan, algorithm imports, tests, services or physical steps.
Overlapping timers remain separate. Equal action duration is not equal path.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OUT = C / 'performance_comparison_r1557'
SOURCE_SHA = 'cbe6e048db8ddf56cdc96dd16dc8d524eba4878e81d071aeae9fb7cd49f55348'
CASES = [('baseline1530', 1531, 1521, 1532, 'link_r1528/experiments/affinity_full_r1530/physics'),
         ('candidate1554', 1555, 1521, 1556, 'link_r1552/experiments/thread_switch_full_r1554/physics')]
INPUTS = {}


def need(value, message):
    if not value:
        raise ValueError(message)


def reference(path):
    path = Path(path).resolve()
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return dict(path=str(path), sha256=h.hexdigest())


def read(path):
    need(Path(path).stat().st_size <= 32 * 1024**2, 'bounded JSON input exceeded')
    ref = reference(path)
    raw = Path(ref['path']).read_bytes()
    need(hashlib.sha256(raw).hexdigest() == ref['sha256'], 'input changed while reading')
    INPUTS[ref['path']] = ref
    return json.loads(raw), ref


def number(value, positive=False):
    need(type(value) in (int, float) and math.isfinite(value)
         and (value > 0 if positive else value >= 0), 'finite nonnegative measured number required')
    return value


def sealed_case(spec):
    label, review_id, source_id, sampler_id, relative = spec
    root = C / relative
    review, review_ref = read(C / ('runtime_review_r%d/results.json' % review_id))
    manifest, manifest_ref = read(C / ('source_manifest_r%d.json' % source_id))
    need(review['cleanup_complete'] is True and review.get('review_error') is None
         and review['source_manifest'] == manifest_ref and review['task_output'] == str(root),
         'review not sealed/cleaned or source/task identity differs: ' + label)
    documents = {}
    for name in ('worker_results.json', 'round_00/results.json', 'configuration_criteria.json',
                 'production_graph_process/parent_results.json', 'sensor_process/parent_results.json', 'command.json',
                 'production_graph_process/child_results.json', 'production_graph_process/thread_schedule.json',
                 'production_graph_process/runtime.json', 'production_graph_process/cpu_affinity.json'):
        value, ref = read(root / name)
        retained = review.get('evidence', {}).get(name)
        if retained is not None:
            need(retained['original_path'] == ref['path'] and retained['original_sha256'] == ref['sha256'],
                 'sealed reviewer input changed: ' + name)
        documents[name] = value
    need(manifest_ref['sha256'] == SOURCE_SHA, 'source1521 differs')
    worker = documents['worker_results.json']
    round_zero = documents['round_00/results.json']
    cfg = documents['configuration_criteria.json']
    command = documents['command.json']
    need(cfg['frozen_source_manifest'] == manifest_ref and command['manifest_sha256'] == manifest_ref['sha256'],
         'actual task manifest differs')
    need(worker['run_id'] == round_zero['run_id'] and worker['finalization_complete'] is True
         and worker['hardware_connected'] is False, 'worker not finalized or wrong run')
    steps = worker['total_physical_steps']
    need(type(steps) is int and steps > 0 and steps == review['physical_steps']
         == round_zero['metrics']['physical_steps'], 'actual physical step counts differ')
    measured = round_zero['metrics']
    wall = number(worker['physics_wall_sec'], True)
    sim = number(measured['simulated_sec'], True)
    need(wall == review['physics_wall_sec'] and sim == review['simulation_time_sec'], 'review/raw timing differs')
    timers = {name: dict(total_sec=number(value), us_per_step=value * 1e6 / steps) for name, value in {
        'actual_owner_wall': wall, 'pure_mj_step': measured['step_wall_sec'],
        'controller': measured['controller_sec'], 'measurement': measured['observation_sec'],
        'serialization': measured['serialization_sec'], 'publication_io': measured['publication_io_sec'],
        'production_graph_update': round_zero['production_graph_sec'],
        'sensor_owner_wait': worker['rgbd_metrics']['pipeline']['owner_wait_sec'],
        'sensor_capture_roundtrip': documents['sensor_process/parent_results.json']['capture_wall_total_sec'],
    }.items()}
    ipc = documents['production_graph_process/parent_results.json']
    need(ipc['includes_child_work_and_wait'] is True, 'IPC clock/scope declaration missing')
    rpc = {}
    for name, values in ipc['synchronous_ipc_wall'].items():
        calls = values['calls']; total = number(values['total_ns']) / 1e9
        need(type(calls) is int and calls > 0, 'actual RPC call count invalid')
        rpc[name] = dict(calls=calls, total_sec=total, us_per_physical_step=total * 1e6 / steps,
            us_per_call=total * 1e6 / calls, calls_per_step=calls / steps, max_sec=number(values['max_ns']) / 1e9,
            nested_components_sec={k: number(values[k]) / 1e9 for k in
                ('send_ns', 'response_wait_read_ns', 'response_validation_ns')})
    child = documents['production_graph_process/child_results.json']
    child_operations = {}
    for name, values in child['operation_costs'].items():
        calls = values['calls']
        need(type(calls) is int and calls > 0, 'child operation call count invalid')
        total = number(values['wall_ns']) / 1e9
        cpu = number(values['thread_cpu_ns']) / 1e9
        child_operations[name] = dict(calls=calls, wall_sec=total, main_thread_cpu_sec=cpu,
            wall_us_per_call=total * 1e6 / calls, main_thread_cpu_us_per_call=cpu * 1e6 / calls,
            wall_us_per_physical_step=total * 1e6 / steps, main_thread_cpu_us_per_physical_step=cpu * 1e6 / steps,
            max_wall_sec=number(values['max_wall_ns']) / 1e9,
            wall_minus_main_thread_cpu_sec=total-cpu, difference_is_not_GIL_wait_measurement=True)
    schedule = documents['production_graph_process/thread_schedule.json']
    graph_runtime = documents['production_graph_process/runtime.json']
    affinity = documents['production_graph_process/cpu_affinity.json']
    need(type(graph_runtime['pid']) is int and graph_runtime['pid'] > 0
         and schedule['pid'] == graph_runtime['pid'] == affinity['pid'] and affinity['role'] == 'graph',
         'actual schedule PID/graph role differs')
    requested = 1.0 if label == 'baseline1530' else .1
    need(cfg['graph_thread_switch_ms'] == schedule['requested_ms'] == requested
         and abs(number(schedule['actual_sec'], True)-requested/1000.) <= 1e-12
         and schedule['scope'] == 'this isolated graph interpreter only'
         and all(schedule[k] is False for k in ('clock_functions_changed','physics_timestep_changed',
             'original_deadlines_changed','asynchronous_commit','actual_os_scheduling_guaranteed')),
         'actual isolated graph thread scheduling differs')
    actions = []
    for ordinal, item in enumerate(review['actions'], 1):
        a, t = item['accepted'], item['terminal']
        if item['verified'] is not True or not isinstance(t, dict):
            actions.append(dict(ordinal=ordinal, verified=False)); continue
        need(a['goal_id'] == t['goal_id'] == item['goal_id'], 'accepted/terminal action identity differs')
        elapsed_wall = number(t['wall_monotonic_ns'] - a['wall_monotonic_ns']) / 1e9
        elapsed_source = number(t['source_ns'] - a['source_ns']) / 1e9
        actions.append(dict(ordinal=ordinal, verified=True, caller=a['caller'], goal_id=a['goal_id'],
            duration_sec=number(a['duration_sec'], True), accepted_to_terminal_wall_sec=elapsed_wall,
            accepted_to_terminal_source_sec=elapsed_source, state=t['state'], error_code=t['error_code']))
    return dict(label=label, review_ref=review_ref, review=review, manifest=manifest, source=manifest_ref,
        root=root, sampler_id=sampler_id, config=cfg, command=command, physical_steps=steps, simulation_sec=sim,
        owner_wall_sec=wall, overall_rtf=sim / wall, independent_timers=timers, ipc=rpc,
        ipc_scope=ipc['ipc_metrics_clock'], actions=actions,
        child_operations=child_operations, child_process=dict(wall_sec=number(child['wall_sec'], True),
            process_cpu_sec=number(child['process_cpu_sec']),
            scope='entire graph process lifetime, all threads; not summed with main-thread operation CPU'),
        schedule=schedule, schedule_ref=INPUTS[str(root/'production_graph_process/thread_schedule.json')],
        original_acceptance={k:review.get(k) for k in ('original30_checks_passed','candidate_full_phase_passed',
            'all32_evidence_checks_passed','diagnostic_dataset_accepted','caller_behavior_evidence_complete',
            'common_face_identity_fallback_verified','hardware_acceptance','real_time_performance_accepted','lift_tested')},
        phase_passed=review.get('candidate_full_phase_passed') is True)


def sample_groups(candidate):
    review = candidate['review']; binding = review['cpu_policy_binding']
    need(binding['passed'] is True, 'actual CPU startup proof incomplete')
    startup = binding['proof']; private_ns = startup['net_namespace']
    host_ns = candidate['command']['host_net_namespace']
    need(private_ns != host_ns and startup['source_manifest'] == candidate['source'], 'private/host scope invalid')
    for row in startup['roles']:
        for field in ('receipt', 'runtime', 'direction_contract'):
            if field in row:
                _, actual = read(row[field]['path']); need(actual == row[field], 'startup evidence changed')
    roles = {r['namespace_pid']: r for r in startup['roles']}
    sampler, sampler_ref = read(C / ('performance_r%d/results.json' % candidate['sampler_id']))
    need(sampler['unit_after'].get('ActiveState') in ('inactive', 'failed')
         and str(sampler['unit_after'].get('MainPID', 0)) == '0', 'owned task was not stopped at sampler completion')
    criteria, _ = read(C / ('performance_r%d/criteria.json' % candidate['sampler_id']))
    need(criteria['physics_output'] == str(candidate['root']) and criteria['period_sec'] == 2,
         'sampler task/cadence differs')
    path = C / ('performance_r%d/samples.jsonl' % candidate['sampler_id'])
    need(path.stat().st_size <= 128 * 1024**2, 'sampler byte bound exceeded')
    sample_ref = reference(path); INPUTS[sample_ref['path']] = sample_ref
    groups = {k: dict(process_observations=0, thread_observations=0, outside_budget=0,
                     incomplete=0, sampling_errors=0, wall_ns=0, cpu_ns=0) for k in ('host', 'private', 'unknown')}
    coverage = Counter(); masks = defaultdict(Counter); examples = []; count = 0; last_index = -1
    private_unmapped = 0; role_differences = Counter(); budget = set(range(4, 12))
    with path.open() as stream:
        for line in stream:
            sample = json.loads(line); count += 1
            need(sample['index'] == last_index + 1 and count <= 1000, 'sampler index/bound differs')
            last_index = sample['index']
            for proc in sample['processes']:
                ns = proc.get('net_namespace')
                group = 'host' if ns == host_ns else 'private' if ns == private_ns else 'unknown'
                g = groups[group]; g['process_observations'] += 1
                g['incomplete'] += int(proc.get('complete_sample') is not True)
                g['sampling_errors'] += len(proc.get('sampling_errors', []))
                g['wall_ns'] += number(proc.get('sampling_wall_ns', 0)); g['cpu_ns'] += number(proc.get('sampling_cpu_ns', 0))
                role = roles.get(proc.get('namespace_pid')) if group == 'private' else None
                category = role['category'] if role else group + '_unmapped'
                coverage[category] += 1; private_unmapped += int(group == 'private' and role is None)
                for thread in proc['threads']:
                    actual = thread['cpus']
                    need(type(actual) is list and actual and all(type(x) is int and x >= 0 for x in actual)
                         and actual == sorted(set(actual)), 'actual thread mask invalid')
                    g['thread_observations'] += 1; masks[category][tuple(actual)] += 1
                    if not set(actual) <= budget:
                        g['outside_budget'] += 1
                        if len(examples) < 24:
                            examples.append(dict(sample=sample['index'], group=group, host_pid=proc['pid'],
                                namespace_pid=proc.get('namespace_pid'), net_namespace=ns, cpus=actual))
                    if role:
                        allowed = [role['expected_main_cpus']] if thread['namespace_tid'] == role['namespace_pid'] else role['allowed_thread_masks']
                        if actual not in allowed: role_differences[category] += 1
    need(count == sampler['samples'] and reference(path) == sample_ref, 'sampler is not sealed/stable')
    for g in groups.values():
        g['capture_wall_sec'] = g.pop('wall_ns') / 1e9; g['capture_cpu_sec'] = g.pop('cpu_ns') / 1e9
    original = review['cpu_affinity_observation']
    return dict(sampler_result=sampler_ref, samples=sample_ref, sample_count=count, host_namespace=host_ns,
        private_namespace=private_ns, groups=groups, coverage=dict(coverage), private_unmapped=private_unmapped,
        unsampled_private_roles=[r['category'] for r in roles.values() if not coverage[r['category']]],
        mask_counts={k: [dict(cpus=list(cpus),observations=n) for cpus,n in values.items()] for k,values in masks.items()},
        private_role_mask_differences=dict(role_differences), outside_examples=examples,
        private_cpu_budget_issue_observed=groups['private']['outside_budget'] > 0,
        original_review=candidate['review_ref'], original_cpu_observation=original,
        original_summary_canonical_json_sha256=hashlib.sha256(json.dumps(original, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest(),
        explanation='Original CPU summaries count budget-outside masks before namespace classification. Host-owned wrappers may contain the target module in argv but are not private execution roles. Raw summaries and reviews remain unchanged.',
        role_difference_cause_not_inferred=True, unknown_masks_not_silently_ignored=True,
        continuous_coverage=False, both_selected_samplers_have_affinity_fields=True,
        capture_cost_scope='process capture function only; excludes other sampler work; not added to task/child timings')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expected-candidate-review-sha256', required=True)
    args = parser.parse_args()
    need(not OUT.exists(), '1557 output exists; do not overwrite')
    need(reference(C/'runtime_review_r1555/results.json')['sha256'] == args.expected_candidate_review_sha256,
         'candidate review is not the explicitly selected sealed result')
    old, new = [sealed_case(case) for case in CASES]
    need(old['source'] == new['source'] and old['manifest'] == new['manifest'],
         'selected contrast changed source or source selection records')
    contrast = new['review'].get('thread_switch_contrast', {})
    need(contrast.get('passed') is True and contrast['parameter_only'] is True
         and contrast['previous_review'] == old['review_ref']
         and contrast['actual_schedule'] == new['schedule_ref']
         and contrast['buffered_reader_candidate_enabled'] is False
         and contrast['physical_threshold_changed'] is False, 'sealed single-factor proof missing')
    for key in ('actual_graph_import','actual_schedule_source'):
        actual = reference(contrast[key]['path'])
        need(actual == contrast[key], 'sealed graph scheduling proof changed')
        INPUTS[actual['path']] = actual
    manifest = new['manifest']['canonical_source_sha256']
    need(manifest.get(contrast['actual_schedule_source']['path']) == contrast['actual_schedule_source']['sha256'],
         'scheduling source not bound to unchanged1521')
    changed = sorted(k for k in set(old['config']) | set(new['config']) if old['config'].get(k) != new['config'].get(k))
    allowed = sorted(['graph_thread_switch_ms','gpu_inference_channel','render_session','monitor_evidence','model'])
    need(changed == allowed, 'unexpected task configuration differences')
    for key in ('model','monitor_evidence'):
        need(old['config'][key]['sha256'] == new['config'][key]['sha256'], 'same bytes differ: '+key)
    for case in (old, new):
        for key in ('model','monitor_evidence','gpu_inference_channel','render_session'):
            actual = reference(case['config'][key]['path'])
            need(actual == case['config'][key], 'bound task artifact changed: '+key)
            INPUTS[actual['path']] = actual
    paired = []
    for i in range(max(len(old['actions']), len(new['actions']))):
        x = old['actions'][i] if i < len(old['actions']) else None
        y = new['actions'][i] if i < len(new['actions']) else None
        equal = bool(x and y and x['verified'] and y['verified'] and x['caller'] == y['caller']
                     and abs(x['duration_sec'] - y['duration_sec']) <= 1e-9)
        paired.append(dict(ordinal=i + 1, baseline=x, candidate=y, same_nominal_duration=equal,
            wall_ratio_baseline_over_candidate=(x['accepted_to_terminal_wall_sec'] / y['accepted_to_terminal_wall_sec']
                if equal and y['accepted_to_terminal_wall_sec'] > 0 else None),
            matching_scope='same ordinal, caller and nominal duration; trajectory equality not established',
            trajectory_equality_established=False, causal_speedup_claimed=False))
    namespace_reports = {case['label']: sample_groups(case) for case in (old,new)}
    comparison = {k: dict(baseline=old['independent_timers'][k], candidate=new['independent_timers'][k],
        per_step_ratio_baseline_over_candidate=(old['independent_timers'][k]['us_per_step'] / new['independent_timers'][k]['us_per_step']
            if new['independent_timers'][k]['us_per_step'] else None)) for k in old['independent_timers']}
    child_comparison = {k:dict(baseline=old['child_operations'].get(k),candidate=new['child_operations'].get(k))
        for k in sorted(set(old['child_operations']) | set(new['child_operations']))}
    def public(case):
        return {k: case[k] for k in ('label','review_ref','source','physical_steps','simulation_sec','owner_wall_sec',
            'overall_rtf','phase_passed','ipc','ipc_scope','child_process','schedule','schedule_ref','original_acceptance')}
    report = dict(schema=1, kind='post_seal_descriptive_thread_switch_comparison', helper=reference(__file__),
        baseline=public(old), candidate=public(new), existing_source_changes=[],
        declared_single_factor='graph interpreter switch interval 1ms to .1ms',
        configuration_difference_keys=changed, session_identity_changes_are_not_algorithm_parameters=True,
        buffered_reader_candidate_enabled=False, observer32_candidate_enabled=False,
        owner_stage_cpu_measurement_available=False,
        owner_stage_cpu_limitation='Existing worker/round metrics record phase wall time, not per-phase owner CPU; no CPU values reconstructed from wall time.',
        independent_timer_comparison=comparison, child_operation_comparison=child_comparison,
        nominal_duration_action_pairs=paired, namespace_observations=namespace_reports,
        same_action_durations=(len(old['actions']) == len(new['actions']) and all(x['same_nominal_duration'] for x in paired)),
        input_replay_identical=False, generated_trajectory_equality_established=False, raw_wall_difference_is_causal_speedup=False,
        GIL_cause_proved=False, os_scheduling_guaranteed=False, overlapping_timers_summed=False,
        timing_scope='Real host monotonic/perf_counter measurements; source durations shown separately. Controller contains RPC waits; graph update and sensor capture overlap other timers; never sum these rows. Child operation CPU is main-thread CPU; process_cpu_sec includes all process threads and broader lifetime.',
        hardware_accepted=False, real_time_performance_accepted=False, original_acceptance_changed=False,
        physical_steps_executed_by_comparison=0, source_or_history_modified=False, input_references=list(INPUTS.values()))
    need(all(reference(ref['path']) == ref for ref in INPUTS.values()), 'closed input changed before output')
    sys.path.insert(0, str(W))
    from simulation_validation.isolation import _storage
    storage, binding = _storage(OUT, 'ssd'); OUT.mkdir()
    report['storage_binding'] = binding
    with (OUT / 'results.json').open('x', encoding='utf-8') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, sort_keys=True, allow_nan=False); stream.write('\n')
    rows = ['| 计时项 | 基线 µs/step | 候选 µs/step |', '|---|---:|---:|']
    rows += ['| %s | %.3f | %.3f |' % (k,v['baseline']['us_per_step'],v['candidate']['us_per_step']) for k,v in comparison.items()]
    note = ('原1531/1555各项验收结果保持不变。计时项存在嵌套或并行，不能相加；每步均值仍受阶段构成影响。'
            '相同名义动作时长不证明路径或输入相同，总wall差异不证明GIL根因或固定输入加速。\n\n'
            + '\n'.join(rows) + '\n\n宿主、私有及未知命名空间的CPU预算外观测分别记录；原摘要及review引用保留于results.json。'
            '采样不是连续覆盖，也没有通过实时性能或真机验收。\n')
    (OUT / 'REPORT.md').write_text(note, encoding='utf-8')
    storage.validate(OUT, expected=binding)
    print(json.dumps(dict(output=str(OUT),results=reference(OUT/'results.json'),physical_steps_executed=0)))


if __name__ == '__main__':
    main()
