"""One post-review, read-only comparison; writes only new performance1537 output.

No trajectory scan, algorithm imports, tests, services or physical steps.
Overlapping timers remain separate. Equal action duration is not equal path.
"""
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OUT = C / 'performance_comparison_r1537'
CASES = [('baseline1510', 1518, 1506, 'link_r1508/experiments/rgb_valid_caller_full_r1510/physics'),
         ('candidate1530', 1531, 1521, 'link_r1528/experiments/affinity_full_r1530/physics')]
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
    label, review_id, source_id, relative = spec
    root = C / relative
    review, review_ref = read(C / ('runtime_review_r%d/results.json' % review_id))
    manifest, manifest_ref = read(C / ('source_manifest_r%d.json' % source_id))
    need(review['cleanup_complete'] is True and review.get('review_error') is None
         and review['source_manifest'] == manifest_ref and review['task_output'] == str(root),
         'review not sealed/cleaned or source/task identity differs: ' + label)
    documents = {}
    for name in ('worker_results.json', 'round_00/results.json', 'configuration_criteria.json',
                 'production_graph_process/parent_results.json', 'sensor_process/parent_results.json', 'command.json'):
        value, ref = read(root / name)
        retained = review.get('evidence', {}).get(name)
        if retained is not None:
            need(retained['original_path'] == ref['path'] and retained['original_sha256'] == ref['sha256'],
                 'sealed reviewer input changed: ' + name)
        documents[name] = value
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
        root=root, config=cfg, command=command, physical_steps=steps, simulation_sec=sim,
        owner_wall_sec=wall, overall_rtf=sim / wall, independent_timers=timers, ipc=rpc,
        ipc_scope=ipc['ipc_metrics_clock'], actions=actions,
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
    sampler, sampler_ref = read(C / 'performance_r1532/results.json')
    need(sampler['unit_after'].get('ActiveState') in ('inactive', 'failed')
         and str(sampler['unit_after'].get('MainPID', 0)) == '0', 'owned task was not stopped at sampler completion')
    criteria, _ = read(C / 'performance_r1532/criteria.json')
    need(criteria['physics_output'] == str(candidate['root']) and criteria['period_sec'] == 2,
         'sampler task/cadence differs')
    path = C / 'performance_r1532/samples.jsonl'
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
        original1531_review=candidate['review_ref'], original1531_cpu_observation=original,
        original_summary_canonical_json_sha256=hashlib.sha256(json.dumps(original, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest(),
        explanation='Original1531 counts budget-outside masks before namespace classification. Host-owned wrappers may contain the target module in argv but are not private execution roles. Raw summary and review remain unchanged.',
        role_difference_cause_not_inferred=True, unknown_masks_not_silently_ignored=True,
        continuous_coverage=False, prior1512_has_no_affinity_fields=True,
        capture_cost_scope='process capture function only; excludes other sampler work; incremental cost versus1512 not established')


def main():
    need(not OUT.exists(), '1537 output exists; do not overwrite')
    old, new = [sealed_case(case) for case in CASES]
    a, b = old['manifest'], new['manifest']
    changed = [p for p,h in a['canonical_source_sha256'].items() if b['canonical_source_sha256'].get(p) != h]
    need(changed == [str(W / 'simulation_validation/process_affinity.py')], 'undeclared existing source change')
    record_keys = ['production_candidate_record', 'perception_candidate_record', 'arrival_input_capture_record', 'sensor_stream_codec_record']
    need(all(a[k] == b[k] for k in record_keys), 'original selected record differs')
    configuration_keys = ('task_clock', 'production_graph_config', 'world_object', 'private_initial_scene',
        'initial_qpos', 'initial_qvel', 'initial_ctrl', 'sensor_fault', 'criteria', 'controller',
        'parallel_observation_directions', 'graph_ipc_wall_budget_sec', 'round_sim_sec', 'max_wall_sec')
    need(all(old['config'][k] == new['config'][k] for k in configuration_keys)
         and old['config']['model']['sha256'] == new['config']['model']['sha256'], 'declared same scenario/model/limits differ')
    paired = []
    for i in range(max(len(old['actions']), len(new['actions']))):
        x = old['actions'][i] if i < len(old['actions']) else None
        y = new['actions'][i] if i < len(new['actions']) else None
        equal = bool(x and y and x['verified'] and y['verified'] and x['caller'] == y['caller']
                     and abs(x['duration_sec'] - y['duration_sec']) <= 1e-9)
        paired.append(dict(ordinal=i + 1, baseline=x, candidate=y, same_nominal_duration=equal,
            wall_ratio_baseline_over_candidate=(x['accepted_to_terminal_wall_sec'] / y['accepted_to_terminal_wall_sec']
                if equal and y['accepted_to_terminal_wall_sec'] > 0 else None),
            trajectory_equality_established=False, causal_speedup_claimed=False))
    namespace_report = sample_groups(new)
    comparison = {k: dict(baseline=old['independent_timers'][k], candidate=new['independent_timers'][k],
        per_step_ratio_baseline_over_candidate=(old['independent_timers'][k]['us_per_step'] / new['independent_timers'][k]['us_per_step']
            if new['independent_timers'][k]['us_per_step'] else None)) for k in old['independent_timers']}
    def public(case):
        return {k: case[k] for k in ('label','review_ref','source','physical_steps','simulation_sec','owner_wall_sec','overall_rtf','phase_passed','ipc','ipc_scope')}
    report = dict(schema=1, kind='post_seal_descriptive_cpu_policy_comparison', helper=reference(__file__),
        baseline=public(old), candidate=public(new), existing_source_changes=changed, retained_selection_records=record_keys,
        independent_timer_comparison=comparison, nominal_duration_action_pairs=paired, namespace_observation=namespace_report,
        same_action_durations=(len(old['actions']) == len(new['actions']) and all(x['same_nominal_duration'] for x in paired)),
        input_replay_identical=False, generated_trajectory_equality_established=False, raw_wall_difference_is_causal_speedup=False,
        overlapping_timers_summed=False, timing_scope='Real host monotonic/perf_counter measurements; source durations shown separately. Controller contains RPC waits; graph update and sensor capture overlap other timers; never sum these rows.',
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
    note = ('原1518/1531验收结果保持不变。计时项存在嵌套或并行，不能相加；每步均值仍受阶段构成影响。'
            '相同名义action duration不证明路径或输入相同，总wall差异不归因于纯CPU加速。\n\n'
            + '\n'.join(rows) + '\n\n宿主、私有及未知命名空间的CPU预算外观测分别记录；原1531误分类summary及其完整review哈希保留于results.json。'
            '采样不是连续覆盖，也没有通过实时性能或真机验收。\n')
    (OUT / 'REPORT.md').write_text(note, encoding='utf-8')
    storage.validate(OUT, expected=binding)
    print(json.dumps(dict(output=str(OUT),results=reference(OUT/'results.json'),physical_steps_executed=0)))


if __name__ == '__main__':
    main()
