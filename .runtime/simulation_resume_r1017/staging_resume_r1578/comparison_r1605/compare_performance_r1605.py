"""Post-seal descriptive comparison; no algorithms, tests, services, or steps.

Only root executes after explicitly selecting the sealed review1600 SHA256.
Timer scopes overlap. No residual timing subtraction or fixed-input claim.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OUT = C / 'performance_comparison_r1605'
BASELINE_REVIEW_SHA = 'f0b1fb050d72e96a19a0d0fd2e35518a692df2da30587ec0335c9738695881d1'
SOURCE_SHA = {1562: '2c06041f60ee3929c339273933b8458f94bd08c136b1bda12d815ffa1628fbaa',
              1592: '7419fbf38de0879b422c1f6624590b75e280691908356b497d7c211db969b77b'}
CASES = [('baseline1583', 1589, 1562, 1585, 'link_r1581/experiments/clock_full_r1583/physics', 12, 32),
         ('candidate1599', 1600, 1592, 1601, 'link_r1597/experiments/support_diagnostic_full_r1599/physics', 8, 28)]
INPUTS = {}


def need(value, message):
    if not value:
        raise ValueError(message)


def reference(path):
    path = Path(path).resolve()
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(data)
    return dict(path=str(path), sha256=h.hexdigest())


def read(path, limit=32 * 1024**2):
    path = Path(path)
    need(path.stat().st_size <= limit, 'JSON byte bound exceeded: ' + str(path))
    raw = path.read_bytes()
    ref = dict(path=str(path.resolve()), sha256=hashlib.sha256(raw).hexdigest())
    INPUTS[ref['path']] = ref
    return json.loads(raw), ref


def number(value, positive=False):
    need(type(value) in (int, float) and math.isfinite(value)
         and (value > 0 if positive else value >= 0), 'invalid finite measured number')
    return value


def diagnostics(root, candidate):
    directory = root / 'production_graph/planning_diagnostics'
    summary, summary_ref = read(directory / 'results.json')
    need(summary['timings_are_nested_not_additive'] is True
         and summary['hardware_connected'] is False and summary['verdicts_modified'] is False,
         'diagnostic scope differs')
    completed = summary['completed_calls']
    for value in completed.values():
        need(type(value['calls']) is int and value['calls'] > 0, 'invalid diagnostic call count')
        for name in ('wall_sec', 'thread_cpu_sec', 'wall_p50_sec', 'wall_p95_sec', 'wall_max_sec'):
            number(value[name])
    reports = sorted(p for p in directory.iterdir() if re.fullmatch(r'observation_support_[0-9]{4}\.json', p.name))
    metrics = sorted(p for p in directory.iterdir() if re.fullmatch(r'observation_support_[0-9]{4}_metrics\.json', p.name))
    need(len(reports) <= 256 and len(metrics) <= 256, 'support recorder bound exceeded')
    report_metadata = [dict(path=str(p), bytes=p.stat().st_size) for p in reports]
    rows = []
    for path in metrics:
        metric, metric_ref = read(path, 1024**2)
        record_path = directory / path.name.replace('_metrics.json', '.json')
        need(metric['record']['path'] == str(record_path), 'metrics record escapes paired report')
        report, report_ref = read(record_path, 4 * 1024**2)
        need(report_ref == metric['record'] and report['schema'] == 2
             and report['diagnostic_codec'] == metric['codec'] == 'lossless_support_ticket_arrays_v1'
             and report['verdict_modified'] is False and report['execution_authority'] is False,
             'support report/metrics source or authority differs')
        need(metric['schema'] == 1 and metric['metrics_receipt_write_excluded'] is True
             and metric['encode_totals_include_array_stages'] is True and metric['timings_additive'] is False
             and metric['file_write_is_not_fsync_or_device_latency'] is True
             and metric['hardware_connected'] is False, 'support metrics timing scope differs')
        stages = {}
        for name, stage in metric['stages'].items():
            need(type(stage['calls']) is int and stage['calls'] > 0, 'invalid measured stage count')
            stages[name] = dict(calls=stage['calls'], wall_sec=number(stage['wall_ns']) / 1e9,
                measured_thread_cpu_sec=number(stage['thread_cpu_ns']) / 1e9)
        rows.append(dict(sequence=int(path.name.split('_')[2]), metrics=metric_ref, record=report_ref,
            source_stamp_ns=report['source_stamp_ns'],
            original_call_wall_sec=number(metric['original_call_wall_ns']) / 1e9,
            original_call_thread_cpu_sec=number(metric['original_call_thread_cpu_ns']) / 1e9,
            completed_record_wall_sec=number(metric['completed_record_wall_ns']) / 1e9,
            recorder_lock_wait_sec=number(metric['recorder_lock_wait_ns']) / 1e9,
            measured_stages=stages, record_bytes=record_path.stat().st_size,
            blob_written_bytes=metric['blob_written_bytes'], blob_writes=metric['blob_writes'],
            blob_reuses=metric['blob_reuses'], blob_occurrences=metric['blob_occurrences'],
            recorder_total_thread_cpu_available=False,
            recorder_total_cpu_sec=None, stage_timers_must_not_be_summed=True))
    if not candidate:
        need(not metrics, 'baseline unexpectedly has per-call recorder metrics')
    return dict(summary=summary_ref, instrumentation_wall_sec=number(summary['instrumentation_wall_sec']),
        instrumentation_thread_cpu_sec=None, instrumentation_thread_cpu_available=False,
        completed_calls=completed, support_call_count=summary['observation_support_calls'],
        support_record_count=len(reports), support_metrics_count=len(metrics), support_record_metadata=report_metadata,
        record_errors=summary['observation_support_record_errors'],
        recording_complete_as_reported=summary['observation_support_recording_complete'],
        pending_at_snapshot=summary['pending_at_snapshot'], per_support_call_metrics=rows,
        baseline_support_call_wall_cpu_and_record_splits_available=False if not candidate else None,
        nested_timers_summed=False, timer_residuals_computed=False,
        scope='Instrumentation includes multiple wrappers/recorders and lock waits. Service and geometry timers can contain nested calls. Per-record wall includes lock wait and excludes its metrics receipt write; stage encode totals include array sub-stages. No sums across these categories and no subtraction from task or instrumentation wall.',
        legacy_report_payloads_decoded=False, typed_arrays_replayed=False,
        support_calls_across_runs_paired_as_identical_inputs=False)


def resources(root, sampler_id, growth_gib, admission_gib):
    base = C / ('performance_r%d' % sampler_id)
    result, result_ref = read(base / 'results.json')
    criteria, criteria_ref = read(base / 'criteria.json')
    launch, launch_ref = read(result['launch_criteria']['path'])
    budget, budget_ref = read(result['absolute_budget_plan']['path'])
    start = result['launch_available_bytes']; stop = result['stop_available_bytes']; gib = 1024**3
    need(type(start) is int and start >= admission_gib * gib
         and stop == max(20 * gib, start - growth_gib * gib), 'actual resource admission/stop differs')
    need(budget_ref == result['absolute_budget_plan'] == criteria['absolute_budget_plan']
         and launch_ref == result['launch_criteria'] == criteria['launch_criteria']
         and criteria['physics_output'] == str(root) and criteria['period_sec'] == 2
         and budget['absolute_task_growth_budget_bytes'] == growth_gib * gib
         and budget['ssd_available_floor_bytes'] == 20 * gib
         and budget['minimum_available_before_start_bytes'] == admission_gib * gib
         and launch['absolute_budget_start_available_bytes'] == start
         and launch['absolute_budget_stop_available_bytes'] == stop
         and result['physical_steps_executed_by_sampler'] == 0
         and result['unit_after']['ActiveState'] in ('inactive', 'failed'), 'resource custody is not sealed')
    path = base / 'samples.jsonl'
    need(path.stat().st_size <= 128 * 1024**2, 'sampler byte bound exceeded')
    sample_ref = reference(path); INPUTS[sample_ref['path']] = sample_ref
    minimum = start; maximum = 0; count = 0; previous = None; largest_gap = 0.; observed = False
    with path.open() as stream:
        for raw in stream:
            row = json.loads(raw); free = row['ssd_free_bytes']
            need(row['index'] == count and count < 1000 and type(free) is int and free >= 0,
                 'sampler indexing/space invalid')
            need(row['stop_available_bytes'] == stop
                 and row['global_growth_bytes_since_launch'] == max(0, start - free)
                 and row['resource_limit_reached'] is (free <= stop), 'resource sample accounting differs')
            if previous is not None:
                largest_gap = max(largest_gap, number(row['at_ns'] - previous) / 1e9)
            previous = row['at_ns']; minimum = min(minimum, free); maximum = max(maximum, max(0, start - free))
            observed = observed or row['resource_limit_reached']; count += 1
    need(count == result['samples'] and count > 0 and minimum == result['minimum_available_bytes_observed']
         and maximum == result['maximum_global_growth_observed_bytes']
         and result['resource_limit_reached'] is observed, 'resource final extrema differ')
    return dict(result=result_ref, criteria=criteria_ref, budget=budget_ref, launch=launch_ref, samples=sample_ref,
        growth_budget_GiB=growth_gib, admission_GiB=admission_gib, floor_GiB=20,
        launch_available_bytes=start, stop_available_bytes=stop, minimum_available_bytes=minimum,
        maximum_global_growth_bytes=maximum, resource_limit_observed=observed,
        sample_count=count, nominal_period_sec=2, largest_actual_sample_gap_sec=largest_gap,
        sampler_wall_sec=number(result['wall_sec']), end_reason=result['end_reason'],
        unrelated_writers_included=True, monitoring_is_not_hard_byte_ceiling=True,
        resource_stop_is_algorithm_failure=False, resource_stop_does_not_count_as_pass=True)


def sealed_case(spec, expected_review_sha):
    label, review_id, source_id, sampler_id, relative, growth, admission = spec
    root = C / relative
    review, review_ref = read(C / ('runtime_review_r%d/results.json' % review_id))
    source, source_ref = read(C / ('source_manifest_r%d.json' % source_id))
    need(review_ref['sha256'] == expected_review_sha and source_ref['sha256'] == SOURCE_SHA[source_id],
         'explicit sealed review/source SHA differs')
    need(review['cleanup_complete'] is True and review.get('review_error') is None
         and review['source_manifest'] == source_ref and review['task_output'] == str(root), 'review not sealed or wrong task')
    documents = {}
    for name in ('worker_results.json', 'round_00/results.json', 'configuration_criteria.json'):
        document, ref = read(root / name); documents[name] = document
        retained = review.get('evidence', {}).get(name)
        if retained is not None:
            need(retained['original_path'] == ref['path'] and retained['original_sha256'] == ref['sha256'],
                 'sealed input changed: ' + name)
    worker = documents['worker_results.json']; rnd = documents['round_00/results.json']; cfg = documents['configuration_criteria.json']
    need(cfg['frozen_source_manifest'] == source_ref and worker['run_id'] == rnd['run_id']
         and worker['finalization_complete'] is True and worker['hardware_connected'] is False,
         'worker/source/run not finalized')
    steps = worker['total_physical_steps']; measured = rnd['metrics']
    need(type(steps) is int and steps > 0 and steps == measured['physical_steps'] == review['physical_steps'],
         'physical step count differs')
    wall = number(worker['physics_wall_sec'], True); sim = number(measured['simulated_sec'], True)
    need(wall == review['physics_wall_sec'] and sim == review['simulation_time_sec'], 'actual source/wall mismatch')
    timers = {k: dict(wall_sec=number(measured[v]), thread_cpu_sec=None, stage_cpu_available=False)
              for k, v in [('mj_step', 'step_wall_sec'), ('controller', 'controller_sec'),
                           ('measurement', 'observation_sec'), ('serialization', 'serialization_sec'),
                           ('publication_io', 'publication_io_sec')]}
    actions = []
    for ordinal, item in enumerate(review['actions'], 1):
        a, t = item.get('accepted'), item.get('terminal')
        row = dict(ordinal=ordinal, verified=item.get('verified') is True, goal_id=item['goal_id'],
                   accepted=a, terminal=t, action_stage_cpu_available=False, action_stage_cpu_sec=None)
        if isinstance(a, dict):
            row.update(caller=a['caller'], nominal_duration_sec=number(a['duration_sec'], True))
        if isinstance(a, dict) and isinstance(t, dict):
            need(a['goal_id'] == t['goal_id'] == item['goal_id'], 'action identities differ')
            row.update(accepted_to_terminal_wall_sec=number(t['wall_monotonic_ns'] - a['wall_monotonic_ns']) / 1e9,
                       accepted_to_terminal_source_sec=number(t['source_ns'] - a['source_ns']) / 1e9)
        actions.append(row)
    return dict(label=label, review=review_ref, source=source_ref, run_id=worker['run_id'],
        physical_steps=steps, simulation_sec=sim, physics_wall_sec=wall, real_time_factor=sim/wall,
        config=cfg, separate_owner_wall_timers=timers, actions=actions,
        diagnostics=diagnostics(root, source_id == 1592), resources=resources(root, sampler_id, growth, admission),
        original_acceptance={k: review.get(k) for k in ('original30_checks_passed', 'candidate_full_phase_passed',
            'all32_evidence_checks_passed', 'diagnostic_dataset_accepted', 'caller_behavior_evidence_complete',
            'clock_publication_candidate_full_phase_passed', 'support_diagnostic_codec_contrast', 'resource_stage_outcome')})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expected-candidate-review-sha256', required=True)
    args = parser.parse_args()
    need(re.fullmatch(r'[0-9a-f]{64}', args.expected_candidate_review_sha256), 'explicit SHA256 required')
    need(not OUT.exists(), '1605 output exists; no overwrite or automatic retry')
    old = sealed_case(CASES[0], BASELINE_REVIEW_SHA)
    new = sealed_case(CASES[1], args.expected_candidate_review_sha256)
    pairs = []
    for i in range(max(len(old['actions']), len(new['actions']))):
        a = old['actions'][i] if i < len(old['actions']) else None
        b = new['actions'][i] if i < len(new['actions']) else None
        same = bool(a and b and a['verified'] and b['verified'] and a.get('caller') == b.get('caller')
                    and a.get('nominal_duration_sec') == b.get('nominal_duration_sec'))
        pairs.append(dict(ordinal=i+1, baseline=a, candidate=b, same_ordinal_caller_nominal_duration=same,
            matching_scope='descriptive ordinal/caller/duration only; path/input equality unproven',
            causal_speedup_claimed=False))
    config_diff = {k: dict(baseline=old['config'].get(k), candidate=new['config'].get(k))
                   for k in sorted(set(old['config']) | set(new['config'])) if old['config'].get(k) != new['config'].get(k)}
    # No configuration differences are silently called the controlled source factor.
    # A frozen source change does not prove identical images, candidates, or paths.
    source_plan, source_plan_ref = read(C / 'support_diagnostic_plan_r1592/criteria.json')
    need(source_plan['source_manifest'] == new['source'], 'source1592 plan does not bind candidate')
    old.pop('config'); new.pop('config')
    report = dict(schema=1, kind='post_seal_descriptive_support_diagnostic_comparison', helper=reference(__file__),
        baseline=old, candidate=new, source_plan=source_plan_ref, configuration_differences=config_diff,
        action_pairs=pairs, both_runs_completed_candidate_phase=(old['original_acceptance']['candidate_full_phase_passed'] is True and new['original_acceptance']['candidate_full_phase_passed'] is True),
        shorter_incomplete_run_is_not_complete_task_speedup=True, same_initial_scene_does_not_prove_same_planning_inputs=True,
        support_call_count_change_not_silently_paired=True, fixed_input_replay=False,
        generated_trajectory_equality_established=False, whole_wall_difference_is_causal_speedup=False,
        timings_are_nested_not_additive=True, timer_residual_subtraction_performed=False,
        missing_CPU_not_inferred_from_wall=True, physics_steps_executed_by_comparison=0,
        hardware_accepted=False, real_time_performance_accepted=False, lift_tested=False,
        original_acceptance_changed=False, source_or_history_modified=False, input_references=list(INPUTS.values()))
    need(all(reference(r['path']) == r for r in INPUTS.values()), 'closed input changed during comparison')
    sys.path.insert(0, str(W))
    from simulation_validation.isolation import _storage
    storage, binding = _storage(OUT, 'ssd'); OUT.mkdir(); report['storage_binding'] = binding
    with (OUT/'results.json').open('x') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False); stream.write('\n')
    lines = ['完整任务计时为描述性比较；相同初始场景不证明相同输入、候选或轨迹。原验收结果保持不变。', '',
        '|任务|步数|仿真秒|物理 wall 秒|RTF|support 调用/记录/metrics|资源增长/起跑 GiB|触线|',
        '|---|---:|---:|---:|---:|---|---|---|']
    for r in (old, new):
        d=r['diagnostics']; q=r['resources']
        lines.append('|{}|{}|{:.3f}|{:.3f}|{:.4f}|{}/{}/{}|{}/{}|{}|'.format(r['label'],r['physical_steps'],r['simulation_sec'],r['physics_wall_sec'],r['real_time_factor'],d['support_call_count'],d['support_record_count'],d['support_metrics_count'],q['growth_budget_GiB'],q['admission_GiB'],q['resource_limit_observed']))
    lines += ['', '若候选提前失败，较短总 wall 不能算完整任务加速。详细动作真实/仿真间隔、名义时长及 schema2 原函数与记录分段见 results.json。旧版没有 support 单次分段，未推算 CPU 或纯 IO。总 instrumentation 与各调用、编码与数组子阶段存在嵌套，未相加或相减。8/20/28 与旧12/20/32资源条件独立列出；资源停止不计算法失败或通过。']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n')
    storage.validate(OUT, expected=binding)
    print(json.dumps(dict(output=str(OUT), results=reference(OUT/'results.json'), physical_steps_executed=0)))


if __name__ == '__main__':
    main()
