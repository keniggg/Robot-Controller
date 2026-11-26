"""Pure validation of pre-hash-verified evidence; no runtime imports or I/O."""
import math

MANIFEST_SHA = 'b0e30538a77a61a465416228ba091582e14a227129d47794273b9aa2cd6ee007'
ORIGINAL_REVIEW_SHA = 'b83949652e56b0cbfb4d1487c0d5e90958a9a938ec4b0db9b03c1d5cc727bae9'
ORIGINAL_REVIEWER_SHA = '6e9fe673b819cd9922774671324f0912298bf7089b32d8f9b86a435803611ace'
ERROR = "TypeError: 'NoneType' object is not iterable"
REASON = 'ARM lifecycle evidence incomplete: ' + ERROR
POLICY = 'isolated_arm_same_word_commit_barrier_v1'
ARM = 'actual_arm_lifecycle_handoff'
DIAGNOSTIC = 'actual_arrival_input_capture_dataset'
CALLER = 'actual_perception_candidate_loaded'
SOURCE_ROLES = {
    'worker': 'simulation_validation/a_physics_worker.py',
    'graph_process': 'simulation_validation/graph_process.py',
    'graph': 'simulation_validation/production_sensor_graph.py',
    'execution': 'simulation_validation/virtual_execution.py',
    'barrier': 'simulation_validation/arm_write_barrier_candidate.py',
    'feedback': 'simulation_validation/virtual_feedback.py',
    'feedback_contract': 'simulation_validation/virtual_feedback_contract.cpp',
    'codec': 'src/real-arm/alicia_d_driver/include/alicia_d_driver/sdk_position_codec.hpp',
    'original_arm': 'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py',
}


class EvidenceError(ValueError):
    pass


def need(condition, message):
    if not condition:
        raise EvidenceError(message)


def integer(value, minimum=0):
    return type(value) is int and value >= minimum


def vector(value, label, length=8):
    need(type(value) is list and len(value) == length, label + ': vector dimension')
    need(all(type(x) in (int, float) and math.isfinite(x) for x in value), label + ': finite non-bool numbers required')
    return value


def validate(bundle):
    """Validate graph-only supplementary evidence. Null never denotes zero."""
    old = bundle['original_review']
    need(bundle['original_review_ref']['sha256'] == ORIGINAL_REVIEW_SHA, 'original review binding')
    need(bundle['original_reviewer_ref']['sha256'] == ORIGINAL_REVIEWER_SHA, 'original reviewer binding')
    need(bundle['manifest_ref']['sha256'] == MANIFEST_SHA, 'manifest binding')
    checks = old['checks']
    need(len(checks) == 32 and set(checks) == set(old['expected_check_names'])
         and all(type(v) is bool for v in checks.values()), 'original check set')
    need(checks[ARM] is False and checks[DIAGNOSTIC] is False
         and all(v for k, v in checks.items() if k not in (ARM, DIAGNOSTIC)), 'original failure scope')
    need(old['arm_write_barrier']['errors'] == [ERROR] and old['reasons'].count(REASON) == 1,
         'original parser exception differs')
    need(old['cleanup_complete'] is True and old.get('review_error') is None, 'original review completion')
    cfg = bundle['configuration']
    graph = bundle['graph_configuration']
    execution = bundle['execution_configuration']
    arm_cfg = bundle['arm_configuration']
    status = bundle['execution_status']
    sources = bundle['source_references']
    frozen = bundle['manifest']['canonical_source_sha256']
    for role, relative in SOURCE_ROLES.items():
        ref = sources[role]
        need(ref['path'] == bundle['worktree'] + '/' + relative
             and frozen.get(ref['path']) == ref['sha256'], 'source binding: ' + role)
    need(cfg['frozen_source_manifest'] == bundle['manifest_ref'], 'actual manifest binding')
    need(cfg['source'] == sources['worker'] and execution['source'] == sources['execution']
         and arm_cfg['source'] == sources['barrier'] and arm_cfg['original_arm_source'] == sources['original_arm'],
         'actual source configuration binding')
    need(all(k in cfg and cfg[k] is None for k in
         ('trajectory_component', 'main_motion_speed_component', 'motion_stage')), 'graph-only component mode required')
    need(cfg['virtual_execution'] is True and cfg['task_clock'] == 'physics'
         and cfg['production_graph_config'] == bundle['graph_parameters_ref']
         and graph['parameter_record'] == bundle['graph_parameters_ref'], 'graph parameters/mode binding')
    need(all(c['arm_write_barrier_candidate'] is True for c in (cfg, graph, execution, status)), 'ARM activation')
    need(graph['hardware_connected'] is False and execution['hardware_connected'] is False
         and status['hardware_connected'] is False, 'isolated mode')
    need(arm_cfg['enabled'] is True and arm_cfg['policy'] == POLICY
         and arm_cfg['scope'] == dict(qualified_phase=True, task_clock='physics', virtual_execution=True)
         and arm_cfg['drain_budget_ns'] == 100000000, 'ARM policy/scope')
    need(all(arm_cfg[k] is False for k in
         ('production_source_modified', 'production_class_modified', 'original_arm_callable_modified'))
         and arm_cfg['original_arm_callable_sha256'] == 'b521240efe030fec66b1ea2ceee75da2607d9ded1617628abe816d33a8d4ae3d',
         'original ARM callable changed')
    need(old['arm_write_barrier']['source_predicates_unchanged'] is True, 'original native predicate evidence')
    epoch = bundle['physical_reference_configuration']['task_clock_binding']['source_epoch_ns']
    need(integer(epoch, 1), 'source epoch')
    actions = [item['accepted'] for item in old['actions'] if item['verified'] is True]
    accepted = {item['envelope_sha256']: item for item in actions}
    reports = bundle['lifecycle_reports']
    need(len(reports) >= 2 and len(reports) == len(old['arm_write_barrier']['reports']), 'ARM report count')
    bound_goals, suppressed = [], {}
    for wrapped, previous_report in zip(reports, old['arm_write_barrier']['reports']):
        report = wrapped['record']
        need(wrapped['reference'] == previous_report['record'], 'exact ARM record binding')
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
        for name in ('action_goal.bin', 'template.bin', 'wire_plan.bin', 'physical_plan.bin'):
            need(report[name] == wrapped['verified_inputs'][name], 'ARM original input hash')
        action = accepted.get(report['action_goal.bin']['sha256'])
        need(action is not None and action['start_ns'] == report['fixed_start_ns']
             and action['goal_id'] == previous_report['goal_id'], 'ARM accepted action binding')
        bound_goals.append(action['goal_id'])
        words = report['retained_sdk_words']
        need(type(words) is list and len(words) == 7 and all(integer(n) and n <= (4095 if i < 6 else 1000)
             for i, n in enumerate(words)), 'retained SDK word type/range')
        need(len(report['suppressed']) == previous_report['suppressed'], 'ARM report suppression count')
        for entry in report['suppressed']:
            step = entry['next_real_step']
            need(integer(step, 2) and step <= old['physical_steps'] and step not in suppressed,
                 'suppressed step duplicate/invalid')
            need(integer(entry['source_ns'], 1) and report['entered_ns'] <= entry['source_ns'] <= report['exit_source_ns']
                 and entry['retained_write_stamp_ns'] == report['retained_write_stamp_ns'], 'suppressed source binding')
            suppressed[step] = (wrapped['reference'], report, entry)
    need(len(bound_goals) == len(set(bound_goals)) and set(bound_goals) == {a['goal_id'] for a in actions[3:]},
         'ARM lifecycle action coverage')
    need(integer(status['arm_optional_commits_suppressed'])
         and status['arm_optional_commits_suppressed'] == len(suppressed)
         == old['arm_write_barrier']['suppressed_commits'] and suppressed, 'suppressed count')
    pairs = bundle['physical_pairs']
    need(len(pairs) == len(suppressed), 'physical pair count')
    commits = bundle['actual_commits']
    need(all(integer(c['record']['next_real_step'], 1) and integer(c['record']['stamp_ns'], 1)
             for c in commits), 'SDK commit identity types')
    need(all(a['record']['next_real_step'] < b['record']['next_real_step']
             and a['record']['stamp_ns'] < b['record']['stamp_ns']
             for a, b in zip(commits, commits[1:])), 'SDK commit order/duplicate')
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
        before_ctrl = vector(before['measurement']['ctrl'], 'previous ctrl')
        ctrl = vector(current['measurement']['ctrl'], 'current ctrl')
        need(ctrl == before_ctrl, 'actual control changed')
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
        need(vector(receipt['positions'], 'retained SDK positions') == ctrl
             and receipt['sdk_position_words'] == report['retained_sdk_words']
             and all(type(x) is int for x in receipt['sdk_position_words']), 'retained SDK value/words')
        need(not any(receipt['next_real_step'] < c['record']['next_real_step'] <= step for c in commits),
             'intervening SDK commit')
        verified.append(dict(step=step, lifecycle_record=report_ref, retained_sdk_receipt=retained[0]['reference'],
            previous_trace=pair['previous_ref'], current_trace=pair['current_ref'],
            component_telemetry='not applicable to graph mode' if velocity is None else 'explicit finite zero vector',
            zero_velocity_authority='unchanged source-bound suppress_commit/_stationary executed before its recorded suppressed entry',
            exact_same_ctrl=True, unique_retained_receipt=True, no_intervening_sdk_commit=True))
    need(seen == set(suppressed), 'physical step coverage')
    return dict(passed=True, verified_suppressed_steps=verified, source_bound_roles=list(SOURCE_ROLES),
        null_interpreted_as_zero=False, following_step_constrained=False, physical_thresholds_changed=False,
        original_native_predicates_unchanged=True, hardware_acceptance=False, real_time_acceptance=False)
