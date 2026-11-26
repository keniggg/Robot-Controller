"""Read-only physical cross-check AFTER the caller's original ARM prerequisites.

Zero suppressed commits preserve the original vacuous physical cross-check.
For nonzero commits, nullable component telemetry is inapplicable to graph mode;
zero commanded velocity is proved by the bound, executed _stationary contract.
No physical/task run, step, goal, or source-manifest revision is hard-coded.
The nine executable contract versions are explicitly pinned for semantic review.
"""
import hashlib
import json
import math
from pathlib import Path

SOURCES = {
    'worker': ('simulation_validation/a_physics_worker.py', '6b5c0d329fe58573420c5bc083436ac8b962b66327f77a7707129e2e3376735d'),
    'graph_process': ('simulation_validation/graph_process.py', 'ad672f578ce70f784bc25eda369415e6a7802bf52327c05f3693caa92c544f4b'),
    'graph': ('simulation_validation/production_sensor_graph.py', '871aee2631d1c6c6c271dac88b206f741dd31fb2b4b510cc8144c103082f0d29'),
    'execution': ('simulation_validation/virtual_execution.py', '1d2dca57a0b64586f68dd4d65101a07f93bceeb2581b5caad9265c04fa700c92'),
    'barrier': ('simulation_validation/arm_write_barrier_candidate.py', '85dad96fb9bc48b00f5fa7b7c63a586c86070a2499ff9648e6f41864bfe13812'),
    'feedback': ('simulation_validation/virtual_feedback.py', '0cc4f046a760c433f18ca0e33a8c7270e938c9b8da0f6984f94862a766387b31'),
    'feedback_contract': ('simulation_validation/virtual_feedback_contract.cpp', '842efabffa4b53a4172551a37d97fbb782b67049908125bcc950f5fd8cc0f356'),
    'codec': ('src/real-arm/alicia_d_driver/include/alicia_d_driver/sdk_position_codec.hpp', 'ddc50be66ec18743ccf34c711245dd627406394baf3e4833b1ed176a5ad2af6a'),
    'original_arm': ('src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py', 'b0c75d0477538f66e9d39d3c8a10e169715981b75063d4a91624fe7cd6be3e01'),
}
POLICY = 'isolated_arm_same_word_commit_barrier_v1'


class EvidenceError(ValueError):
    pass


def need(value, message):
    if not value:
        raise EvidenceError(message)


def integer(value, minimum=0):
    return type(value) is int and value >= minimum


def vector(value, label):
    need(type(value) is list and len(value) == 8, label + ': vector dimension')
    need(all(type(x) in (int, float) and math.isfinite(x) for x in value), label + ': finite non-bool numbers required')
    return value


def validate_owner_evidence(bundle):
    """Pure half, for a pre-hash-verified bundle and finite negative fixtures."""
    reports = bundle['lifecycle_reports']
    checked_reports = bundle['checked_arm_reports']
    status = bundle['execution_status']
    need(len(reports) >= 2 and len(reports) == len(checked_reports), 'ARM report coverage')
    need(integer(status['measured_physics_steps'], 1), 'actual measured physical step count')
    suppressed = {}
    for wrapped, checked_report in zip(reports, checked_reports):
        report = wrapped['record']
        need(wrapped['reference'] == checked_report['record'], 'exact ARM record binding')
        need(report['policy'] == POLICY and report['passed'] is True and report['lifecycle_cleared'] is True,
             'ARM lifecycle not passed')
        need(all(report[k] is False for k in ('source_timestamps_changed', 'action_bytes_changed',
             'native_arm_predicates_changed', 'original_arm_retried', 'hardware_connected')), 'ARM lifecycle changed')
        need(all(integer(report[k], 1) for k in ('entered_ns', 'drained_source_ns', 'exit_source_ns',
             'drain_deadline_ns', 'deadline_ns', 'fixed_start_ns', 'retained_write_stamp_ns')), 'ARM time types')
        need(report['drain_budget_ns'] == 100000000
             and report['drain_deadline_ns'] == min(report['entered_ns'] + 100000000, report['deadline_ns'])
             and report['deadline_ns'] <= report['fixed_start_ns']
             and report['entered_ns'] <= report['drained_source_ns'] < report['drain_deadline_ns']
             and report['drained_source_ns'] <= report['exit_source_ns'] < report['deadline_ns'], 'ARM fixed time bounds')
        need(integer(checked_report['suppressed']) and len(report['suppressed']) == checked_report['suppressed'],
             'ARM report suppression count')
        for entry in report['suppressed']:
            step = entry['next_real_step']
            need(integer(step, 2) and step <= status['measured_physics_steps'] and step not in suppressed,
                 'suppressed step duplicate/invalid')
            need(integer(entry['source_ns'], 1) and report['entered_ns'] <= entry['source_ns'] <= report['exit_source_ns']
                 and entry['retained_write_stamp_ns'] == report['retained_write_stamp_ns'], 'suppressed source binding')
            suppressed[step] = (wrapped['reference'], report, entry)
    supplied_steps = bundle['suppressed_steps']
    need(type(supplied_steps) in (list, set, tuple) and all(integer(step, 2) for step in supplied_steps)
         and len(supplied_steps) == len(set(supplied_steps)) and set(supplied_steps) == set(suppressed),
         'caller suppressed step coverage')
    need(integer(status['arm_optional_commits_suppressed'])
         and status['arm_optional_commits_suppressed'] == len(suppressed), 'suppressed count')
    if not suppressed:
        return dict(suppressed_count=0, physical_crosscheck_exercised=False,
            verified_suppressed_steps=[], zero_velocity_claimed=False,
            reason='no suppressed commit; original caller ARM prerequisites remain required',
            following_step_constrained=False, null_interpreted_as_zero=False)
    cfg, graph = bundle['configuration'], bundle['graph_configuration']
    execution, arm_cfg = bundle['execution_configuration'], bundle['arm_configuration']
    sources, frozen = bundle['source_references'], bundle['manifest']['canonical_source_sha256']
    for role, (relative, reviewed_sha) in SOURCES.items():
        ref = sources[role]
        need(ref['path'] == bundle['worktree'] + '/' + relative
             and frozen.get(ref['path']) == ref['sha256'] == reviewed_sha, 'source binding: ' + role)
    need(cfg['frozen_source_manifest'] == bundle['manifest_ref'], 'actual manifest binding')
    need(cfg['source'] == sources['worker'] and execution['source'] == sources['execution']
         and arm_cfg['source'] == sources['barrier'] and arm_cfg['original_arm_source'] == sources['original_arm'],
         'actual source configuration binding')
    need(all(k in cfg and cfg[k] is None for k in ('trajectory_component', 'main_motion_speed_component', 'motion_stage')),
         'graph-only component mode required')
    need(cfg['virtual_execution'] is True and cfg['task_clock'] == 'physics'
         and cfg['production_graph_config'] == bundle['graph_parameters_ref']
         and graph['parameter_record'] == bundle['graph_parameters_ref'], 'graph parameters/mode binding')
    need(all(c['arm_write_barrier_candidate'] is True for c in (cfg, graph, execution, status)), 'ARM activation')
    need(all(c['hardware_connected'] is False for c in (graph, execution, status)), 'isolated mode')
    need(arm_cfg['enabled'] is True and arm_cfg['policy'] == POLICY
         and arm_cfg['scope'] == dict(qualified_phase=True, task_clock='physics', virtual_execution=True)
         and arm_cfg['drain_budget_ns'] == 100000000, 'ARM policy/scope')
    need(all(arm_cfg[k] is False for k in ('production_source_modified', 'production_class_modified', 'original_arm_callable_modified'))
         and arm_cfg['original_arm_callable_sha256'] == 'b521240efe030fec66b1ea2ceee75da2607d9ded1617628abe816d33a8d4ae3d',
         'original ARM callable changed')
    epoch = bundle['physical_reference_configuration']['task_clock_binding']['source_epoch_ns']
    need(integer(epoch, 1), 'source epoch')
    pairs, commits = bundle['physical_pairs'], bundle['actual_commits']
    need(len(pairs) == len(suppressed), 'physical pair count')
    need(all(integer(c['record']['next_real_step'], 1) and integer(c['record']['stamp_ns'], 1) for c in commits),
         'SDK commit identity types')
    need(all(a['record']['next_real_step'] < b['record']['next_real_step']
             and a['record']['stamp_ns'] < b['record']['stamp_ns'] for a, b in zip(commits, commits[1:])),
         'SDK commit order/duplicate')
    verified, seen = [], set()
    for pair in pairs:
        before, current = pair['previous'], pair['current']
        step = current['real_mj_step_calls']
        need(integer(step, 2) and step in suppressed and step not in seen, 'physical pair step duplicate/invalid')
        seen.add(step)
        report_ref, report, entry = suppressed[step]
        need(integer(before['real_mj_step_calls'], 1) and before['real_mj_step_calls'] == step - 1,
             'physical steps not contiguous')
        need(type(current['run_id']) is str and current['run_id'] == before['run_id'] == graph['run_id']
             and current['model_sha256'] == before['model_sha256'] == graph['physical_model_sha256'] == cfg['model']['sha256']
             and integer(current['cycle']) and type(before['cycle']) is int and current['cycle'] == before['cycle'],
             'physical run/model/cycle identity')
        need(all(s['mode'] == 'live_mj_step' and s['hardware_connected'] is False for s in (before, current)),
             'actual physical step mode')
        need(type(before['simulation_time_sec']) in (int, float) and math.isfinite(before['simulation_time_sec'])
             and epoch + round(before['simulation_time_sec'] * 1000000000) == entry['source_ns'], 'actual source step time')
        ctrl = vector(current['measurement']['ctrl'], 'current ctrl')
        need(ctrl == vector(before['measurement']['ctrl'], 'previous ctrl'), 'actual control changed')
        measurement = current['measurement']
        need('commanded_velocity_rad_s' in measurement, 'commanded velocity key missing')
        velocity = measurement['commanded_velocity_rad_s']
        if velocity is not None:
            need(all(v == 0 for v in vector(velocity, 'explicit commanded velocity')), 'nonzero commanded velocity')
        retained = [c for c in commits if c['record']['stamp_ns'] == entry['retained_write_stamp_ns']]
        need(len(retained) == 1, 'retained SDK receipt not unique')
        receipt = retained[0]['record']
        need(receipt['event'] == 'actual_actuator_write_committed' and receipt['hardware_connected'] is False
             and receipt['quantization_applied_before_actual_actuator_write'] is True
             and receipt['motion_intent'] is False, 'retained SDK commit mode/motion')
        need(receipt['next_real_step'] < step and receipt['stamp_ns'] <= entry['source_ns']
             and 0 <= entry['source_ns'] - receipt['stamp_ns'] <= 500000000, 'retained SDK time/step')
        words = report['retained_sdk_words']
        need(type(words) is list and len(words) == 7
             and all(integer(word) and word <= (4095 if i < 6 else 1000) for i, word in enumerate(words)),
             'retained SDK word type/range')
        need(vector(receipt['positions'], 'retained SDK positions') == ctrl
             and receipt['sdk_position_words'] == words and all(type(x) is int for x in receipt['sdk_position_words']),
             'retained SDK value/words')
        need(not any(receipt['next_real_step'] < c['record']['next_real_step'] <= step for c in commits), 'intervening SDK commit')
        verified.append(dict(step=step, lifecycle_record=report_ref, retained_sdk_receipt=retained[0]['reference'],
            previous_trace=pair['previous_ref'], current_trace=pair['current_ref'],
            component_telemetry='not applicable to graph mode' if velocity is None else 'explicit finite zero vector',
            zero_velocity_authority='bound suppress_commit/_stationary executed before its recorded suppressed entry'))
    need(seen == set(suppressed), 'physical step coverage')
    return dict(suppressed_count=len(suppressed), physical_crosscheck_exercised=True,
        verified_suppressed_steps=verified, source_bound_roles=list(SOURCES),
        null_interpreted_as_zero=False, following_step_constrained=False,
        physical_thresholds_changed=False, original_native_predicates_unchanged=True)


def _read_checked(ref):
    raw = Path(ref['path']).read_bytes()
    need(hashlib.sha256(raw).hexdigest() == ref['sha256'], 'file hash changed: ' + ref['path'])
    return json.loads(raw)


def _line_ref(path, number, raw):
    return dict(path=str(path), line=number, line_sha256=hashlib.sha256(raw).hexdigest())


def verify_arm_owner_steps(P, G, source_manifest, actual_config, graph_config,
                          execution_config, arm_config, arm_status, arm_reports, suppressed_steps):
    """Caller retains its complete original source/action/lifecycle prerequisites."""
    P, G = Path(P), Path(G)
    need(G == P / 'production_graph', 'graph path differs from physical run')
    reports = []
    for checked_report in arm_reports:
        ref = checked_report['record']
        need(Path(ref['path']).parent == G / 'arm_write_barrier_candidate', 'ARM record outside actual graph')
        reports.append(dict(reference=ref, record=_read_checked(ref)))
    bundle = dict(lifecycle_reports=reports, checked_arm_reports=arm_reports,
        execution_status=arm_status, suppressed_steps=sorted(suppressed_steps))
    if not suppressed_steps:
        return validate_owner_evidence(bundle)
    worker_path = Path(actual_config['source']['path'])
    worktree = worker_path.parent.parent
    sources = {}
    for role, (relative, _) in SOURCES.items():
        path = worktree / relative
        sources[role] = dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    manifest_ref = actual_config['frozen_source_manifest']
    need(_read_checked(manifest_ref) == source_manifest, 'caller/actual manifest differs')
    parameter_ref = actual_config['production_graph_config']
    _read_checked(parameter_ref)
    wanted = {step + delta for step in suppressed_steps for delta in (-1, 0)}
    samples = {}
    trace = P / 'round_00/trajectory.jsonl'
    with trace.open('rb') as stream:
        for number, raw in enumerate(stream, 1):
            sample = json.loads(raw)
            step = sample['real_mj_step_calls']
            if step in wanted:
                need(step not in samples, 'duplicate physical step')
                samples[step] = (sample, _line_ref(trace, number, raw))
            if step >= max(wanted):
                break
    need(set(samples) == wanted, 'required adjacent physical sample absent')
    pairs = [dict(previous=samples[step - 1][0], previous_ref=samples[step - 1][1],
                  current=samples[step][0], current_ref=samples[step][1]) for step in sorted(suppressed_steps)]
    commits = []
    feedback = G / 'virtual_feedback.jsonl'
    raw_feedback = feedback.read_bytes()
    for number, raw in enumerate(raw_feedback.splitlines(keepends=True), 1):
        item = json.loads(raw)
        if item.get('event') == 'actual_actuator_write_committed':
            commits.append(dict(record=item, reference=_line_ref(feedback, number, raw)))
    reference_path = G / 'virtual_execution/physical_reference/configuration.json'
    reference_raw = reference_path.read_bytes()
    bundle.update(worktree=str(worktree), configuration=actual_config, graph_configuration=graph_config,
        execution_configuration=execution_config, arm_configuration=arm_config,
        source_references=sources, manifest=source_manifest, manifest_ref=manifest_ref,
        graph_parameters_ref=parameter_ref, physical_reference_configuration=json.loads(reference_raw),
        physical_pairs=pairs, actual_commits=commits)
    result = validate_owner_evidence(bundle)
    result.update(source_references=sources, source_manifest=manifest_ref,
        feedback_trace=dict(path=str(feedback), sha256=hashlib.sha256(raw_feedback).hexdigest()),
        physical_reference_configuration=dict(path=str(reference_path), sha256=hashlib.sha256(reference_raw).hexdigest()),
        physical_trace_full_sha256_recomputed=False,
        prerequisite_scope='original reviewer already verifies complete lifecycle/source/actions and full physical trace')
    return result
